# halos-bnxt

A pure, verified, `no_std`, `forbid(unsafe_code)` host driver for Broadcom
NetXtreme-C/E NICs: BCM573xx/574xx (P3/P4), BCM575xx Thor (P5) and
BCM576xx Thor 2 (P7). The hardware knowledge of Linux
`drivers/net/ethernet/broadcom/bnxt/` without the kernel: the HWRM
firmware channel, the firmware's capability and resource queries, ring
allocation for every generation, the four doorbell formats, the TX/RX
descriptor and completion rings, VNICs and L2 filters, async events and
the error-recovery watchdog. `halos-bnxt-model` (`model/`) is a software
NetXtreme with a minimal HWRM firmware.

## Scope

* **HWRM channel** (`hwrm`): requests through the BAR0 window, or by
  reference through a short request when the firmware requires it
  (`SHORT_CMD`) or the request is longer than the window; responses DMA'd
  into one host page; sequence numbers, out-of-sequence responses
  skipped, the response header then the valid byte polled under separate
  bounds, the valid byte cleared; one command in flight. Sync
  `submit`/`poll_command` under the async `exec`, which also checks every
  10 ms that the device is present and the firmware status healthy
  (`hwrm_wait_must_abort()`). Firmware statuses are kept as `HwrmErr`
  (named `HWRM_ERR_CODE_*`, with Linux's errno classes as `ErrClass`).
* **Bring-up** (`Controller::enable`): VER_GET (retried once after an
  FLR's 100 ms), the hcomm status structure / P5 status register,
  FUNC_RESET (four command timeouts), FUNC_QCAPS, QUEUE_QPORTCFG, the
  backing store (below, P5+),
  FUNC_RESOURCE_QCAPS (new resource manager), ERROR_RECOVERY_QCFG (failure
  only clears the capability), FUNC_DRV_RGTR with Linux's async event
  set, FUNC_QCFG (doorbell offset). The interface and firmware versions,
  chip generation, timeouts, window geometry and capabilities land in
  `Detected`.
* **Backing store** (`ctx`, `wire::bs`; P5 and later): the context memory
  Thor firmware keeps in host pages, sent after QUEUE_QPORTCFG and before
  any ring as Linux's `bnxt_alloc_ctx_mem()` does. Legacy
  FUNC_BACKING_STORE_QCAPS (sent silently; a failure means no host
  contexts) or, when FUNC_QCAPS says `BS_V2_SUPPORTED` (Thor 2),
  QCAPS_V2 walked type by type through `next_valid_type`. Every type sized
  as Linux does: L2 QPs + QP1s, L2 SRQs and CQs, every VNIC and ring
  table, every statistics context, the slow-path TQM ring (VNICs + QPs +
  its minimum) and one fast-path TQM ring per CoS queue (or per instance
  bit), rounded to the entry multiple and clamped; with RoCE firmware
  (unless `Config::roce_contexts` is off, Linux's kdump case) the extra
  QPs/SRQs/CQs, MR/AV (with the AV split) and timers, the
  `SW_MAX_RESOURCE_LIMITS` variant included. Page tables at Linux's
  levels (`bnxt_alloc_ctx_pg_tbls()`: one level up to 512 pages or when
  asked, two above that or for TQM/MRAV/RoCE QPs), valid PTEs, the
  firmware's initial value written into every entry
  (`bnxt_init_ctx_mem()`), all carved from one caller arena
  (`Controller::set_context_memory`, given back by `into_parts`); then
  FUNC_BACKING_STORE_CFG (the full 0x150-byte request, or Linux's 256-byte
  legacy length when `max_ext_req_len` is shorter) or one CFG_V2 per type
  and instance ending with `BS_CFG_ALL_DONE`. An arena too small fails
  `enable` with `BufferTooSmall { need, .. }` and leaves the plan in
  `Detected::backing_store`; none at all is `Invalid::NoContextMemory`.
* **Rings**: ring reservation (FUNC_CFG), statistics contexts, NQs (P5+)
  or completion rings used as event rings (before P5), the async event
  ring, TX rings with their completion ring, RX rings with their
  completion ring and an optional aggregation ring, ring groups before
  P5, NQ-attached completion rings with caller handles on P5+; one-page
  rings by address, larger ones by a page table (with P5's PTE bits).
* **Doorbells** (`wire::db`): pre-P5 32-bit per-ring keys (CP update and
  re-arm flags; written twice on P3 chips), P5 64-bit with the xid, P7
  with `DBR_VALID`, the epoch bit and the CQ arm toggle.
* **Data path**: TX short BDs (no offload) or a long BD with its
  extension (L4/IP checksum, VLAN insertion) plus short BDs, opaque with
  slot and BD count, TX_L2 and coalesced completions; RX packet BDs,
  two-entry L2 completions with checksum, RSS hash, VLAN and error bits,
  aggregation buffers for frames larger than an RX buffer, completions in
  posting order checked; completion rings and NQs consumed by valid bit
  with update and re-arm doorbells; queues move between contexts by
  `state()`/`from_parts`.
* **VNIC and filters**: VNIC_ALLOC (default flag), VNIC_CFG (ring group
  before P5, default RX and completion ring on P5), CFA_L2_FILTER_ALLOC
  for the MAC, CFA_L2_SET_RX_MASK.
* **Events and link**: async events decoded (link, RESET_NOTIFY,
  ERROR_RECOVERY, PF unload, port module), `on_event` returning a
  `Reaction`; PORT_PHY_QCFG.
* **Health and recovery**: `HealthRegs` from ERROR_RECOVERY_QCFG (BAR0 and
  GRC locations through window 3), `HealthMonitor::poll` as a sync
  function (stopped heartbeat, moved reset counter, device gone) and
  RESET_NOTIFY both yield `Escalation::Recover` with the firmware's waits;
  `recover` runs Linux's ladder: the primary function's wait and the host
  reset register sequence (through window 2), the post-reset wait, then
  VER_GET every 200 ms until the firmware answers.
* **Teardown**: every free in Linux's order, FUNC_DRV_UNRGTR.

### Linux files covered

| Linux | Here |
|-------|------|
| `bnxt_hwrm.c` (`__hwrm_req_init()`, `__hwrm_send()`, `__hwrm_to_stderr()`, `hwrm_wait_must_abort()`), `bnxt_hwrm.h` | `hwrm.rs`, `wire/hwrm.rs`, `ctrl.rs` (`exec`) |
| `include/linux/bnxt/hsi.h` (`struct input`/`output`, `hwrm_short_input`, the 26 request/response layouts used, `hwrm_async_event_cmpl`, `hcomm_status`, `HWRM_ERR_CODE_*`) | `wire/hwrm.rs`, `wire/cmd.rs`, `wire/cmpl.rs`, `wire/event.rs`, `regs.rs` |
| `bnxt.h` (`tx_bd`, `tx_bd_ext`, `rx_bd`, `tx_cmp`, `rx_cmp`, `rx_cmp_ext`, `rx_agg_cmp`, `nqe_cn`, `DB_*`, `DBR_*`, `TX_CMP_VALID()`, `BNXT_GRCPF_REG_*`, `BNXT_FW_HEALTH_*`, `BNXT_FW_STATUS_*`, `CHIP_NUM_*`, `BNXT_CHIP_P*()`) | `wire/bd.rs`, `wire/cmpl.rs`, `wire/db.rs`, `regs.rs`, `quirks.rs` |
| `bnxt.c` backing store: `bnxt_alloc_ctx_mem()`, `bnxt_hwrm_func_backing_store_qcaps()`, `_qcaps_v2()`, `bnxt_init_ctx_initializer()`, `bnxt_setup_ctxm_pg_tbls()`, `bnxt_alloc_ctx_pg_tbls()`, `bnxt_alloc_ctx_mem_blk()`, `bnxt_init_ctx_mem()`, `bnxt_hwrm_set_pg_attr()`, `bnxt_hwrm_func_backing_store_cfg()`, `bnxt_backing_store_cfg_v2()`, `bnxt_hwrm_func_backing_store_cfg_v2()`; `bnxt.h` `MAX_CTX_PAGES`, `BNXT_CTX_*`, `BNXT_SET_CTX_PAGE_ATTR()`; `hsi.h` the four backing-store layouts | `ctx.rs`, `wire/bs.rs`, `ctrl.rs` |
| `bnxt.c` bring-up: `bnxt_fw_init_one_p1()`/`_p2()`, `bnxt_hwrm_ver_get()`, `bnxt_try_map_fw_health_reg()`, `bnxt_hwrm_func_reset()`, `__bnxt_hwrm_func_qcaps()`, `bnxt_hwrm_queue_qportcfg()`, `bnxt_hwrm_func_resc_qcaps()`, `bnxt_hwrm_error_recovery_qcfg()`, `bnxt_map_fw_health_regs()`, `bnxt_hwrm_func_drv_rgtr()`, `bnxt_hwrm_func_qcfg()` | `ctrl.rs`, `health.rs` |
| `bnxt.c` rings: `__bnxt_hwrm_reserve_pf_rings()`, `bnxt_hwrm_stat_ctx_alloc()`, `hwrm_ring_alloc_send_msg()`, `bnxt_set_rx_ring_params_p5()`, `bnxt_hwrm_ring_alloc()`, `bnxt_hwrm_set_async_event_cr()`, `bnxt_hwrm_ring_grp_alloc()`, `bnxt_hwrm_ring_free()`, `bnxt_set_db()`, `bnxt_set_db_mask()`, `bnxt_db_write()`, `bnxt_db_nq()`, `bnxt_db_nq_arm()`, `bnxt_db_cq()`, `bnxt_alloc_ring()` | `ctrl.rs`, `ring.rs`, `queue.rs`, `wire/db.rs` |
| `bnxt.c` data path: `bnxt_start_xmit()` (long BD path), `bnxt_txr_db_kick()`, `bnxt_lhint_arr[]`, `__bnxt_poll_work()`, `__bnxt_tx_int()`, `bnxt_rx_pkt()`, `bnxt_agg_bufs_valid()`, `bnxt_poll_p5()`, `bnxt_init_one_rx_ring_rxbd()`; `bnxt_xdp.c` `bnxt_xmit_bd()` (short BD path) | `tx.rs`, `rx.rs`, `queue.rs` |
| `bnxt.c` VNIC: `bnxt_hwrm_vnic_alloc()`, `bnxt_hwrm_vnic_cfg()`, `bnxt_hwrm_l2_filter_alloc()`, `bnxt_hwrm_cfa_l2_set_rx_mask()`, `bnxt_update_link()` | `ctrl.rs` |
| `bnxt.c` health: `bnxt_async_event_process()`, `bnxt_fw_health_check()`, `bnxt_fw_health_readl()`, `bnxt_force_fw_reset()`, `bnxt_reset_all()`, `bnxt_fw_reset_writel()`, `bnxt_fw_reset_task()` (POLL_FW) | `health.rs`, `ctrl.rs` (`on_event`, `recover`) |
| `bnxt.c` `bnxt_pci_tbl`, `board_info[]` | `quirks.rs` |

## Layout and ownership

```
src/
  lib.rs      public API; Layers, Who owns what, Concurrency, Lifecycle tables
  regs.rs     BAR0 (`BNXT`: HWRM windows and triggers, GRC windows) and BAR1 (`BNXT_DB`)
  wire/       hwrm (envelope, statuses), cmd (22 commands), bs (backing store), bd, cmpl, event, db
  hwrm.rs     the channel: submit / progress / finish
  ctx.rs      context memory (backing store): sizing, page-table levels, arena layout
  ring.rs     ring memory (page tables), the device-written ring consumer
  queue.rs    BD producer ring (DescRing + raw index), doorbell store, Nq
  tx.rs rx.rs data path
  health.rs   health registers, HealthMonitor, Escalation
  ctrl.rs     Controller, Config, Timeouts, Retries, Detected
  quirks.rs   bnxt_pci_tbl, chip generations
  error.rs    hw::errors! table
  proofs.rs   Kani harnesses
```

* `Controller<M, D>`: BAR0, the HWRM page, the context memory (P5+), the configuration, `Detected`
  and the lifecycle; one task.
* `Nq<M, D>`: one per MSI-X vector on P5+ (CQ notifications and events),
  and the event ring on every chip; owned by the vector's handler.
* `TxQueue<M, D>`, `RxQueue<M, D>`: BD ring(s), completion ring, a BAR1
  handle and the firmware's names; the unit of data-path exclusion.
* `HealthMonitor`: plain state for the caller's timer.
* `Vnic`, `L2Filter`, statistics context ids: plain numbers.

### Decisions

* **Two BARs, two handles.** The controller holds BAR0 only; queues hold
  their own BAR1 handle (`M2` in the alloc signatures), so a queue moved
  to another context or process needs only its doorbell page.
* **No IRQ handle.** bnxt has no interrupt cause register: a vector means
  "look at this ring". Before P5 each queue's completion ring has its own
  vector (Linux's non-shared rings); on P5+ an NQ per vector routes
  `Notice::Cq { handle }` to the queue the caller tagged at allocation.
* **The event ring is the caller's.** Linux shares NQ/CP ring 0 between
  completions and async events; here the event ring is a separate `Nq`
  whose `Notice::Event`s go to `Controller::on_event`, which returns a
  `Reaction` and never waits. Data CQs attach to other NQs.
* **TX completion per send.** No `NO_CMPL` batching: each send's first
  BD asks for a completion and `reap` reports how many BDs it released;
  `TX_L2_COAL_CMP` is handled the same way through `sq_cons_idx`.
* **RX aggregation is part of the RX queue** (`with_agg`): its ring
  shares the completion ring and the concurrency domain.
* **Generations are detected, not configured.** The PCI id says what the
  function is; VER_GET's `chip_num` picks the row of the generation
  ladder (P3 double doorbells, P4, P5, P7), Linux's
  `BNXT_CHIP_P*()`.
* **A firmware status is not a device failure.** A command the firmware
  fails or a timeout leaves the state alone (Linux keeps going); only an
  all-ones read moves to `Failed`.
* **Context memory is one caller arena.** Linux `dma_alloc_coherent()`s
  every context page and table page; here the caller gives one 4 KiB
  aligned buffer and the driver lays the tables out in it in a fixed
  order (type, instance, top table, second-level tables, data), so the
  layout is a pure function of the plan (`CtxPlan::first_page`) and
  nothing is allocated. The firmware sees only bus addresses
  (`bus_addr_at` per page), so the arena may be IOVA-scattered. Its size
  is known only after QCAPS: a short arena fails `enable` with the size
  needed and the plan in `Detected`. Every `enable` re-sends the
  configuration (Linux skips it while `BNXT_CTX_FLAG_INITED`; the reset
  inside `enable` and a recovery make re-sending the uniform rule).
* **Firmware trace buffers are not configured.** QCAPS_V2 may name
  debug-trace types (SRT, CRT, ...) that Linux backs when it can and
  skips when it cannot; this driver always skips them (they are
  instrumentation, read only by Linux's coredump).
* **Health registers through BAR0 only.** Locations in configuration
  space or BAR1 are `Unsupported::RegSpace` (the capability is cleared,
  as Linux clears it on its own mapping errors).

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire/db` | T3 | Kani: every legacy value carries the masked index, the ring's key and CP update/arm flags, no epoch (`legacy_doorbells`); every P5/P7 value carries the xid, `PATH_L2`, the masked index, `DBR_VALID` and the epoch bit exactly on P7, the toggle only in a P7 CQ arm, the type the ring and operation call for, and no stray bits (`wide_doorbells`); proptest decode round-trip; unit tests against `bnxt_db_write()`/`DB_CP_*` values |
| `wire/cmpl` | T3 | Kani: the device's `n`th write is valid at raw index `n`, the previous pass's and the zeroed ring's are not, passes alternate (`completion_validity_across_wraps`); proptest round-trips of TX, RX, async and NQ entries and validity against a device model |
| `wire/bd` | T3 | Kani: opaque round-trip, first-BD word fields (type, count, end, length) and the oversize limit (`tx_bd_fields`), length hints monotone (`length_hints`); unit tests against `bnxt_lhint_arr[]` |
| `wire/hwrm`, `hwrm` geometry | T3 | Kani: `Done` exactly when ours, plausibly long and valid (`response_progress`); the window and by-reference lengths stay in the driver's buffers whatever VER_GET says (`channel_geometry`); unit tests of the header, short request and status classes |
| `wire/cmd`, `wire/event` | T3/T1 | Kani: RESET_NOTIFY fatal exactly for reason 2, waits never zero (`reset_notify_decode`); unit tests placing RING_ALLOC fields at `hsi.h` offsets, VER_GET's 8/16-bit version rule, the event bitmap; offsets generated from `hsi.h` with a layout script; the model decodes every request independently at the same offsets |
| `ctx`, `wire/bs` | T3 | Kani: `bnxt_alloc_ctx_pg_tbls()`'s levels (a shape exactly when 1..=512² pages, data pages cover the bytes with less than a page spare, two levels exactly past 512 pages or when asked, every table ≤ 512 entries, second-level tables cover the data; `ctx_levels`), the entry count stays in `[min, max]` and is the next multiple away from the bounds (`ctx_entries`), context PTEs valid without ring `LAST` bits and the attribute byte (`ctx_entries_and_attrs`), every type and instance placed right after the previous so no page is shared and all fit (`ctx_arena_is_disjoint` for the types, `ctx_instances_are_end_to_end` within one); proptests: shapes against a literal transcription of Linux's code, rounding/clamping, plans whose pages and enables add up; unit tests of the plan with and without RoCE, the tables and initial values written, QCAPS/QCAPS_V2 decodes and CFG/CFG_V2 at `hsi.h` offsets |
| `ring`, `regs`, `health`, `ctrl` bounds | T3 | Kani: ring and page table fit `mem_bytes`, P5 PTEs mark exactly the last two pages (`ring_layout`); health locations stay inside window 3, status classes partition every word (`health_registers`); the HWRM bound never exceeds the maximum (`command_bounds`); unit tests |
| `hwrm` channel | T2 | Unit tests: window padding and trigger, short requests by reference, empty / out-of-sequence / partial / done, failure status, valid byte cleared |
| `Controller` | T2 | Scenario tests: Linux's 10-command bring-up and what it learns; all four generations bring up, move a frame, tear down and unregister; P3 double doorbells; short-command firmware and a narrow window; a failed mandatory command (its status, state unchanged); optional queries failing soft; VER_GET retried after an FLR; out-of-sequence responses; a response without its valid byte (`ValidBit` timeout, channel reusable); an unhealthy firmware ending a wait; link from PORT_PHY_QCFG and a link event |
| `TxQueue`, `RxQueue`, `Nq` | T2 | Scenario tests: 300 frames through every ring on every generation (valid bits across wraps, P7 epochs checked by the model), long BDs with offloads and three buffers, 9000-byte frames through aggregation rings (P4 and P5), filtering and broadcast, CRC errors, P5/P7 notifications routed by handle with toggles, pre-P5 per-ring vectors, a full ring, moving a queue by `from_parts`; proptest: any frame (60..9000 bytes, 1..4 buffers, checksum or not) on any generation comes back intact |
| Backing store | T2 | `tests/backing.rs`: Thor sizes and configures it before any ring, the model checks every table (entry size, count range, 4 KiB pages, valid PTEs, levels, no page used twice, initial values) and traffic flows; Thor 2 walks QCAPS_V2 (skipping a trace type) and sends 14 CFG_V2 ending `ALL_DONE`, again after close/enable; RoCE firmware gets two-level QP/SRQ/CQ tables, MR/AV and timers on both, and none with `roce_contexts` off; firmware older than 1.9.2 sends nothing and the model refuses RING_ALLOC and STAT_CTX_ALLOC; a failed legacy QCAPS is skipped as Linux does; P3/P4 send nothing; no arena and a short arena fail `enable` (`NoContextMemory`, `BufferTooSmall` with the plan's size) and a bigger one succeeds, the arena comes back from `into_parts`; a short `max_ext_req_len` sends the 256-byte legacy CFG; a failed CFG and a silent CFG_V2 fail `enable` and the next succeeds; a firmware reset forgets it and recovery restores it |
| Health and recovery | T2 | A stopped heartbeat → `Recover` → the primary's host reset (the model's chip resets) → re-enable → traffic; a moved reset counter (non-primary recovery); RESET_NOTIFY with the firmware's waits; a firmware that never returns (`FwReady` timeout, `Failed`); a command during a firmware reset; a vanished device (`Gone`, health `Gone`, rings quiet) |
| Ordering and surprise removal | T2 | `tests/audit.rs`: `probe::audit::fences` and `audit::sync` over bring-up, a queue pair with jumbo frames and NQ notifications, link, teardown and unregister, on P3, P4, P5 and P7, against `BNXT` + `BNXT_DB`: all empty. A `probe::Removal` at every one of the 805 register accesses of attach → context memory → enable (with the backing store) → reserve → event ring → NQ → stat ctx → TX → RX → VNIC → filter → mask → arm → link → first send: every run ends `Gone` or `Ok` with no read lost; none panics or hangs |
| Whole stack | T2+ | `bnxt_wasm_demo` under `wasmtime`: bring-up, three frames (one jumbo, two buffers, aggregation on receive) over loopback with NQ routing, the watchdog armed by an event, a stopped heartbeat and recovery with the host reset, traffic again, teardown |

Counts: 51 unit tests, 47 integration tests (audit 4, backing store 14,
bring-up 12, data path 9, faults 6, properties 2), 4 model tests, 16 Kani
harnesses
(`scripts/kani.sh -p bnxt`, all verified). Miri:
`MIRIFLAGS=-Zmiri-disable-isolation miri test -p halos-bnxt --lib`, clean.
Builds for `wasm32-unknown-unknown`, `wasm32-wasip1` and the bare targets
(`scripts/check.sh --fast -p bnxt`).

### Control-future sizes

`size_of_val` over `ZeroMmio` (both BARs), `HostDma<Vec<u8>>` and
`NopHal` (`tests/audit.rs`, `control_futures_are_send`; all `Send`):

| Future | Bytes |
|--------|-------|
| `exec` | 344 |
| `enable` | 1040 |
| `reserve` | 408 |
| `alloc_nq` | 448 |
| `alloc_tx` | 656 |
| `alloc_rx` | 720 |
| `alloc_vnic` | 520 |
| `add_l2_filter` | 384 |
| `update_link` | 384 |
| `free_rx` | 528 |
| `close` | 384 |
| `recover` | 1000 |

## Performance

The data path writes one 16-byte BD per buffer (two for a long BD) and
one doorbell store per batch (`writeq` on P5+); a completion is one
valid-byte load and a 16-byte read after the fence; nothing allocates,
waits, formats or takes a `Duration`. `benches/datapath.rs` (transmit +
reap, receive + re-post against `ArrayMmio`/`HostDma`/`NopHal`) compiles
in every gate; no numbers recorded yet.

## Integrating

See the "Wiring it into a kernel" block in `src/lib.rs`. BAR0 and BAR1
are separate `Mmio`s; the HWRM buffer is one 4 KiB page (16-byte aligned);
every ring buffer is 4 KiB aligned and sized by `ring_bytes`/`cq_bytes`/
`Nq::bytes` (a ring over more than one page gets a page table appended). Before P5
give each completion ring a distinct `logical_id` (its doorbell index and
vector); on P5+ pass the NQ's ring id and a handle per queue. On P5 and later
give the controller its context memory (`set_context_memory`, 4 KiB
aligned) before `enable`: Linux-sized for production firmware this is
megabytes (RoCE firmware far more, unless `roce_contexts` is off); the
plan in `Detected::backing_store` after a `BufferTooSmall` says exactly
how much. The device owns it until `close` or a recovery. After an
`Escalation::Recover`, drop or forget the queues, `recover`, `enable` and
allocate again.

## Known gaps

* Backing store: firmware debug-trace types (SRT/CRT/RIGP/... trace
  buffers, `bnxt_bs_trace_init()`) are never backed; context memory kept
  across a firmware reset (`BNXT_CTX_MEM_PERSIST`, `next_bs_offset`), the
  crash-dump host buffer (`bnxt_hwrm_crash_dump_mem_cfg()`) and the V2
  split entries' `exact_cnt_bit_map` are not handled; 8 KiB/64 KiB
  context pages (`BNXT_PAGE_SIZE` other than 4 KiB) are not offered.
* KONG channel and co-processor resets (`CO_CPU`), HWRM completions on a
  ring (always polled), the OP-TEE reload path (`ERR_RECOVER_RELOAD`).
* VFs: bound by the table, but FUNC_VF_CFG (reservations, async event
  ring) is not sent; `reserve` is a no-op for a VF.
* TPA (LRO/GRO, `VNIC_TPA_CFG`), RSS (`VNIC_RSS_CFG`, RSS contexts),
  multicast lists, VLAN filters, TX push, GSO/LSO, PTP timestamps,
  coalescing parameters (`RING_CMPL_RING_CFG_AGGINT_PARAMS`), DIM.
* Health registers in PCI configuration space or BAR1, the
  `reset_inprogress` register, FW_SET_TIME (needs a wall clock),
  NVM/firmware update, ethtool queries, link configuration
  (PORT_PHY_CFG), DCB, SR-IOV, ULP/RoCE.
* No QEMU device: model-only.
