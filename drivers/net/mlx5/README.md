# halos-mlx5

A pure, verified, `no_std` host driver for NVIDIA (Mellanox) ConnectX-4
and later NICs (Connect-IB through ConnectX-10 and the BlueField NICs):
the hardware knowledge of Linux `drivers/net/ethernet/mellanox/mlx5/core/`
without the kernel. The device runs firmware; this crate is the host side
of the contract with it: the big-endian initialization segment, the
command queue with its mailbox chains, firmware pages, the health buffer,
event queues, completion queues, the cyclic send and receive queues
of an Ethernet queue pair, receive steering (flow tables, RSS) and the
port registers, as state machines over plain data with every
effect behind a trait the caller implements. No allocation, no locks, no
atomics, no `unsafe`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`;
the same code drives the model's firmware under `wasmtime`
(`drivers/net/mlx5/model/examples/mlx5_wasm_demo.rs`).

**Model-only.** QEMU has no ConnectX, so there is no `boot-qemu`
scenario: `halos-mlx5-model` (a minimal firmware written from the PRM
layouts in `mlx5_ifc.h` and what Linux expects of the device) is the only
device this driver has run against. Real hardware has not been tried.

## Scope

| Implemented | Where |
|-------------|-------|
| BAR0 as a `hw::regs!` map: the initialization segment (`fw_rev`, `cmdif_rev_fw_sub`, `cmdq_addr_h`/`_l_sz` with `nic_interface` and the queue geometry, `cmd_dbell`, `initializing`, the health buffer, `cmd_exec_to`/`cmd_q_init_to`, `health_counter`) and per-UAR-page doorbells (CQ arm, EQ consumer index with and without arm, BlueFlame), all big-endian through `regs::Be<T>` | `regs.rs` |
| The PRM codec: `MLX5_SET`/`MLX5_GET` as `Fld` (bit offset from the MSB, width; an `hw::Field` within its dword) and `Fld64` over any `Prm` container; the `mlx5_ifc.h` fields used, by structure, offsets checkable against `reserved_at_*` | `wire/prm.rs`, `wire/ifc.rs` |
| The command queue entry and mailbox block layouts, the message spread over 16 inline bytes and 512-byte blocks (`mlx5_copy_to_msg()`), the entry signature, delivery and command status codes with Linux's strings | `wire/cmd.rs` |
| 51 firmware commands as values (encode / decode): ENABLE/DISABLE_HCA, QUERY/SET_ISSI, QUERY/MANAGE_PAGES (give, take, can't give), QUERY_HCA_CAP (general, Ethernet; max/cur), SET_HCA_CAP, INIT/TEARDOWN_HCA, ALLOC/DEALLOC_UAR, PD, transport domain, CREATE/DESTROY_MKEY (physical address), CREATE/DESTROY_EQ, CQ, TIS, SQ, RQ, TIR (direct and RSS), MODIFY_SQ/RQ, QUERY_VPORT_STATE, QUERY/MODIFY_NIC_VPORT_CONTEXT (MTU); `handle_hca_cap()`'s edits | `wire/commands.rs`, `wire/caps.rs` |
| Receive steering as commands: CREATE/DESTROY_FLOW_TABLE (NIC RX, level, size), CREATE/DESTROY_FLOW_GROUP with outer-header criteria (DMAC, ethertype, IP protocol), SET/DELETE_FLOW_TABLE_ENTRY forwarding to a TIR or a table, SET_FLOW_TABLE_ROOT (and disconnect), CREATE/DESTROY_RQT, the indirect TIR with the Toeplitz key and hash field selector; Linux's `ttc_rules[]` and `rss_default_config[]` as `TrafficType` | `wire/steering.rs` |
| ACCESS_REG and its registers: HOST_ENDIANNESS (write), DTOR (read, as milliseconds), PAOS (admin state write with `ase`, admin/oper read), PMTU (admin MTU write; max/admin/oper read); `MLX5E_SW2HW_MTU` | `wire/reg.rs` |
| EQE, CQE (`mlx5_cqe64`, error CQEs) and WQE segment (control, Ethernet, data) codecs; ownership-bit rules for EQs and CQs | `wire/eqe.rs`, `wire/cqe.rs`, `wire/wqe.rs` |
| The command channel: two slots as Linux (entry 0 for commands, the last for MANAGE_PAGES), mailbox chains with block numbers and tokens in a caller arena, `prepare`/`ring` (signature, ownership, sync, `Fence::DmaWrite`, doorbell) and `poll` (ownership, `Fence::DmaRead`), `outbox`/`inbox` views | `cmdq.rs` |
| Firmware pages: a caller `PagePool`, boot/init pages at bring-up, run-time page requests (give in chunks, take, clamp at 50000, release-all, "can't give" when the pool is dry), Linux's teardown reclaim with its no-progress bound | `pages.rs`, `ctrl.rs` |
| Event queues: owner bits initialised, `next_eqe_sw()`, the consumer-index doorbell with or without arm, `MLX5_EQ_POLLING_BUDGET` drains, `MLX5_NUM_SPARE_EQE` sizing | `eq.rs` |
| Completion queues: `op_own = 0xf1` initialisation, ownership by wrap count, the `set_ci`/`arm` doorbell record beside the ring, `mlx5_cq_arm()`'s arm word with `arm_sn` and the 64-bit doorbell | `cq.rs` |
| Send queue: control + Ethernet + data segments per caller buffer (1..=62), LSO sends (`MLX5_OPCODE_LSO`: MSS, header inlined after the Ethernet segment, `mlx5e_sq_calc_wqe_attr()`'s unit count), NOP padding at the ring end (`mlx5e_txqsq_get_next_pi()`), checksum offload flags, `mlx5e_notify_hw()` (CQ-update flag on the last WQE, fence, doorbell record, fence, BlueFlame store), completion by `wqe_counter` covering every earlier WQE, error CQEs | `tx.rs` |
| Receive queue: cyclic RQ of one data segment per buffer, the doorbell record after a fence, in-order completions with length, checksum verdict, RSS hash, VLAN, error syndrome | `rx.rs` |
| Receive steering on the controller: an RQT over several RQs (`ethtool_rxfh_indir_default()`), one RSS TIR per traffic type, Linux's L2 table (full-DMAC group: own address, broadcast, up to 30 more; multicast-bit group: allmulti) forwarding to the traffic-type classifier (L4, L3, any groups; seven rules to the RSS TIRs and channel 0's direct TIR), the L2 table made the NIC receive root; address add/remove, allmulti, teardown in reverse, a failed build undone | `steering.rs` |
| The port: `mlx5e_set_dev_port_mtu()` (PMTU, vport MTU, read back with the PMTU fallback), PAOS up/down and queries | `port.rs` |
| Work-queue index arithmetic: slots of free-running `u16` counters, free/in-flight windows, padding, doorbell words | `wq.rs` |
| Health: `mlx5_health_check_fatal_sensors()` (PCI all ones, NIC disabled, NIC software reset, syndrome with reset-for-recovery), `poll_health()`'s miss counter and new-syndrome reports as a sync `HealthMonitor::poll` returning an `Escalation` and the next deadline, `print_health_info()` as data | `health.rs` |
| Control path: `Controller::new` (reads `fw_rev` only), `enable` (`mlx5_function_enable()`: pre-init wait, command interface revision and geometry checks, queue address, init-segment timeouts, init wait, ENABLE_HCA, ISSI, boot pages, DTOR timeouts when the firmware advertises timeouts), `open` (`mlx5_function_open()`: HOST_ENDIANNESS on a physical function, SET_HCA_CAP from the current capability with Linux's edits, init pages, INIT_HCA with `sw_owner_id`, capabilities), UAR, async EQ (page requests, port changes, errors), completion EQs, Ethernet resources (PD, TD, PA mkey, TIS), TX and RX queues (CQ, SQ/RQ in RST, RST → RDY) and direct TIRs, send-error recovery (ERR → RST → RDY), vport state and MAC, `teardown` (`mlx5_function_teardown()`), `recover` (Linux's ladder), `Timeouts::LINUX` from `tout_def_sw_val[]` | `ctrl.rs` |
| `mlx5_core_pci_table` (25 ids, VFs flagged) | `quirks.rs` |

### Linux files covered

| Linux | What came from it |
|-------|-------------------|
| `core/main.c` | `wait_fw_init()`, `mlx5_function_enable/open/close/disable/setup/teardown()`, `mlx5_core_enable/disable_hca()`, `mlx5_core_set_issi()`, `set_hca_ctrl()`, `handle_hca_cap()`, `set_caps()`, `mlx5_core_pci_table` |
| `core/port.c`, `core/vport.c` | `mlx5_access_reg()`, `mlx5_set/query_port_admin_status()`, `mlx5_set_port_mtu()`, `mlx5_query_port_mtu()`, `mlx5_modify_nic_vport_mtu()` |
| `core/fs_cmd.c`, `core/en_fs.c`, `core/lib/fs_ttc.c` | `mlx5_cmd_create_flow_table()`, `mlx5_cmd_create_flow_group()`, `mlx5_cmd_set_fte()`, `mlx5_cmd_update_root_ft()`, `mlx5e_create_l2_table_groups()`, `mlx5e_add_l2_flow_rule()` (full match, allmulti), `mlx5e_fs_set_rx_mode_work()`, `mlx5_create_ttc_table_groups()`, `ttc_rules[]`, `mlx5e_create_flow_steering()` / `mlx5e_destroy_flow_steering()` order |
| `core/en/rqt.c`, `core/en/tir.c`, `core/en/rss.c` | `mlx5e_rqt_init()`, `mlx5e_tir_builder_build_rqt()`, `mlx5e_tir_builder_build_rss()`, `rss_default_config[]`, TT_ANY to channel 0's direct TIR (`en_fs.c`) |
| `core/cmd.c` | `mlx5_cmd_enable()` geometry checks, `cmd_work_handler()` (entry layout, token, ownership, signature, `wmb()` before the doorbell), `poll_timeout()` (+ 1 s, `rmb()`), `mlx5_copy_to/from_msg()`, `mlx5_alloc_cmd_msg()` (chain order, `block_num`, token), `alloc_token()`, delivery and command status strings, `CMD_IF_REV` |
| `core/fw.c` | `mlx5_cmd_init_hca()`, `mlx5_cmd_teardown_hca()`, `mlx5_query_hca_caps()` |
| `core/pagealloc.c` | `mlx5_cmd_query_pages()`, `give_pages()` (and its failure paths), `reclaim_pages()` (corruption check), `req_pages_handler()` (masks, clamp), `mlx5_satisfy_startup_pages()`, `mlx5_reclaim_root_pages()`, `optimal_reclaimed_pages()` |
| `core/eq.c`, `core/lib/eq.h` | `create_map_eq()`, `init_eq_buf()`, `mlx5_eq_async_int()`, `mlx5_eq_comp_int()` (`arm_sn`), `next_eqe_sw()`, `eq_update_ci()`, `gather_async_events_mask()`, `MLX5_ASYNC_EVENT_MASK` |
| `core/cq.c`, `core/wq.c`, `core/wq.h` | the CQ doorbell record, `mlx5_cqwq_get_cqe()`, `mlx5_cqwq_update_db_record()`, `mlx5_wq_cyc_*` |
| `core/health.c` | `mlx5_health_check_fatal_sensors()`, `poll_health()`, `reset_fw_if_needed()`, `mlx5_error_sw_reset()`, `mlx5_health_wait_pci_up()`, `mlx5_health_try_recover()`, `hsynd_str()` |
| `core/lib/tout.c` | `tout_def_sw_val[]`, `mlx5_tout_query_iseg()`, `tout_convert_iseg_to_ms()`, `tout_query_dtor()` |
| `core/en_main.c`, `core/en/params.c`, `core/en_common.c` | `mlx5e_create_sq()`, `mlx5e_modify_sq()`, `mlx5e_create_rq()`, `mlx5e_modify_rq_state()`, `mlx5e_alloc_cq_common()`, `mlx5e_create_cq()`, `mlx5e_build_sq/rq_param()`, `mlx5e_create_tis()`, `mlx5e_create_mkey()` |
| `core/en_tx.c`, `core/en_rx.c`, `core/en/txrx.h` | `mlx5e_sq_xmit_wqe()` (including LSO), `mlx5e_sq_calc_wqe_attr()`, `mlx5e_txwqe_complete()`, `mlx5e_txwqe_build_eseg_csum()`, `mlx5e_notify_hw()`, `mlx5e_post_nop()`, `mlx5e_poll_tx_cq()`, `mlx5e_post_rx_wqes()`, `mlx5e_handle_rx_cqe()` |
| `include/linux/mlx5/device.h`, `driver.h`, `doorbell.h`, `cq.h`, `qp.h`, `mlx5_ifc.h` | `struct mlx5_init_seg`, `struct health_buffer`, `struct mlx5_cmd_layout`, `struct mlx5_cmd_prot_block`, `struct mlx5_eqe`, `struct mlx5_cqe64`, WQE segments, `mlx5_cq_arm()`, `mlx5_write64()`, and the PRM structures of every command above |

## Layout and ownership

| Value | Owns | Context |
|-------|------|---------|
| `Controller<M, D, P>` | BAR0, the command queue page and mailbox arena (`D`), the firmware page pool (`P`), the async EQ, the UAR number, capabilities, `Detected`, the lifecycle | control (one task; `async fn`s take `&mut self`) |
| `Eq<M, D>` (completion) | its entries, consumer index, a BAR0 handle for its UAR doorbells | the context of its interrupt vector |
| `TxQueue<M, D>` / `RxQueue<M, D>` | ring + doorbell record, the CQ's entries + doorbell record, a BAR0 handle | data (one context each; `state()`/`ids()`/`from_parts` move them) |
| `EthResources`, TIR and RQT numbers, `RssTirs` | plain numbers | the caller |
| `RxSteering` | table and group numbers, which L2 entries are set, allmulti | the caller (hands it back to add/remove addresses and to destroy) |
| `HealthMonitor` | the miss counter, last syndrome, latched sensor | the caller's timer (reads BAR0 only) |
| frame buffers, firmware pages | the caller's | — |

The command channel is sync under async: `submit` / `poll_command` /
`service` never wait; `exec` submits and polls under `Timeouts::cmd` while
servicing page requests in the page slot (the firmware may hold a command
until it gets pages) and reading `cmdq_addr_l_sz` every
`Timeouts::fatal_check` so a vanished device or a NIC interface the
firmware took back ends the wait early. Commands are polled
(`CMD_MODE_POLLING`); the interrupt is only a wake-up.

mlx5 registers are big-endian; the driver reads and writes them through
`regs::Be<T>` (a `read32` + swap). `regs!` rows of `Be` type declare no
fields, because a trace records the bus word.

### Decisions

* **One async EQ** carries what Linux splits over three (command, async,
  pages): commands are polled, so the command EQ is not needed, and page
  requests are served by the controller that owns the async EQ, inside
  `exec` and `settle_pages`.
* **SET_HCA_CAP queries MAX first, then CUR** (Linux: CUR then MAX), so the
  current capability is still in the mailbox blocks the SET input uses: the
  4 KiB capability is edited where it lies and never copied through host
  memory.
* **Doorbell records live after their ring in the same buffer** (Linux
  allocates them from a pool); the device only needs `dbr_addr`.
* **The page pool is a trait the controller holds**: Linux allocates system
  pages; the driver only counts what the firmware holds and moves addresses.
* **One mailbox arena**, split between the two slots
  (`MIN_BLOCKS_PER_SLOT` = 16 blocks of 1 KiB each, enough for
  QUERY_HCA_CAP's output followed by SET_HCA_CAP's input).
* **A command timeout fails the device** (Linux leaks the entry and goes on;
  here the slot may still be the firmware's, so the next step is
  `recover`).
* **Recovery**: `Recovery::Linux` issues the firmware reset only for a
  reset-for-recovery syndrome when the firmware supports it; Linux also
  takes the VSC semaphore first (`lock_sem_sw_reset()`), which needs
  vendor configuration-space access this crate does not do, so an
  embedder with several functions picks `Recovery::NoSoftwareReset` for all
  but one.
* **Steering is Linux's L2 table in front of its traffic-type
  classifier, without the VLAN table** Linux puts before them: the L2
  table is the NIC receive root (level 0), the classifier level 1, so
  tagged and untagged frames are steered alike. The classifier always
  exists; a single-queue function points all seven rules at its one
  direct TIR (`TtcDests::direct`), an RSS function points the six hashed
  types at its RSS TIRs and everything else at channel 0's direct TIR, as
  `mlx5e_set_ttc_params()` does. The L2 full-match group is 32 entries
  (Linux: `BIT(15)`); `RxSteering` keeps which are set as a bitmap.
* **RQT indirection is Linux's default** (round robin over the RQs);
  changing the key or the table at run time is recreating the TIRs or
  the RQT (no MODIFY_TIR/MODIFY_RQT).
* **DTOR is read only when the initialization segment advertises
  timeouts** (`tout_is_supported()`), and its values replace the limits
  of `Timeouts` (never the poll intervals); the effective bounds are
  `Controller::timeouts()`. A DTOR read the firmware refuses fails
  `enable`, as Linux fails the load.
* **The vport MTU's result is ignored, as Linux ignores it, unless the
  device failed**: a vanished device during an ignored command still ends
  the operation `Gone` (the removal sweep found this).
* **LSO inlines the caller's header into the WQE**: the one place this
  driver copies frame bytes, at most 256 (Linux allows 366); the device
  segments, fixes lengths and checksums. Sends are bounded by
  `GSO_MAX_SIZE` (64 KiB) and need `max_lso_cap`.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire/prm` | T3 | Kani: `MLX5_SET` then `MLX5_GET` returns the value and leaves every other bit of both dwords alone (`fld_set_get_roundtrip`), 64-bit fields (`fld64_roundtrip`); proptest against a bit-vector model of the PRM layout |
| `wire/cmd` | T3 | Kani: every message byte has one home within the block data of a block the message has (`message_layout_is_injective_and_in_bounds`), `blocks_for` is minimal (`blocks_for_is_minimal`), the entry signature makes the entry xor to `0xff` (`entry_signature_completes_the_xor`); proptest; unit tests of the layout against `mlx5_ifc.h` |
| `wire/eqe`, `wire/cqe`, `wire/wqe` | T3 | Kani: EQ and CQ ownership valid exactly on the device's pass and never for the initial values (`eq_ownership`, `cq_ownership`), WQE segments round-trip (`wqe_segments_roundtrip`), send sizes (`send_sizes`); proptest round-trips |
| `wq`, doorbell words | T3 | Kani: a padded WQE never crosses the ring end and the padding is shorter than it (`send_wqes_never_wrap`), the in-flight window (`outstanding_window`), the arm and EQ doorbell words (`arm_word_fields`), `mlx5_write64()`'s byte order (`be_pair_byte_order`); proptests |
| `regs`, `pages`, `health` | T3 | Kani: init-segment timeouts convert without overflow and monotonically (`iseg_timeouts`), page requests clamp and net out (`page_requests`), the miss counter reports exactly at three (`health_miss_counter`); proptest of page requests; unit tests |
| `wire/steering`, `wire/reg`, LSO layout | T3 | Kani: an LSO header ends before the first data segment and the WQE stays within 16 blocks (`lso_layout`, with the Ethernet segment round-trip), the match fields round-trip and stay in the outer headers (`flow_match_roundtrip`), every RQT entry names a given queue (`rqt_entries_in_range`), DTOR replaces only the limits it sets (`dtor_application`), MTU conversions and port status codes (`mtu_and_port_status`); proptests of the same; unit tests placing flow groups, entries (`flow_context` at 0x40, `match_value` at 0x80, `destination` at 0x340), RQTs, RSS TIRs (key at context 0x28) and register data at `mlx5_ifc.h` offsets |
| `wire/commands`, `wire/caps` | T1 | Unit tests placing each command's fields at `mlx5_ifc.h` offsets (header, contexts at `0x10`/`0x20`, the `wq` at `0x50`, `pas[]` at `0x110`), `handle_hca_cap()`'s edits; the model decodes every command with the same constants and checks them independently |
| `cmdq` | T2 | Unit tests: chained mailboxes (next pointers, block numbers, token), the page slot is the last entry with its own blocks, completion status and output, oversized commands refused; the model checks signature, token, block numbers and alignment on every command |
| `Controller` | T2 | Scenario tests: Linux's bring-up order (13 commands), boot/init page counts, `log_max_qp` edit, init-segment timeouts, ISSI 0/1/unsupported and QUERY_ISSI failure, foreign command interface and queue geometry, non-Ethernet ports, command status / delivery failures (resources undone), a dropped command (timeout → Failed → forceful teardown), the device vanishing mid-command (Gone in < 1 s), an empty pool at boot, a command held until the firmware gets pages, run-time page requests (give, take, can't give), port-change events, teardown returning every page and re-enable |
| `TxQueue`, `RxQueue`, `Eq` | T2 | Scenario tests: a frame each way with events and checksum verdict, 100 loopback frames of 1..=5 buffers through ring wraps and NOP padding, a full ring and segment limits, a send error and its ERR → RST → RDY recovery, an oversized receive, rebuilding queues and EQs, moving a queue between contexts with `from_parts`; proptest: any send sequence (sizes, buffer counts, doorbell batching) arrives intact and in order over loopback |
| Steering, RSS, port, registers | T2 | `tests/steering.rs`: without a root table nothing arrives; own address and broadcast arrive, a foreign unicast and an unlisted multicast do not, a listed multicast does until removed, allmulti takes every group address, the 32-entry group fills; Linux's build and teardown order; a build failing at a group, an entry or the root leaves nothing behind; four RQs behind an RQT and six RSS TIRs: 40 TCP and 40 UDP flows land on the queue the Toeplitz hash (`eth::rss::toeplitz`, Microsoft key) and the round-robin table pick, with that hash in the CQE, every queue used; other IPv4 hashes the addresses only; ARP goes to channel 0. `tests/port.rs`: HOST_ENDIANNESS written at open (not on a VF), DTOR read and applied only with init-segment timeouts, a refused DTOR fails enable, PAOS down stops reception and the vport, PMTU and vport MTU follow `set_mtu`, an oversized frame is dropped by the port, MTU beyond `max_mtu` refused. `tests/datapath.rs`: an LSO send of 2500 bytes at MSS 1000 leaves as three frames with correct IPv4 and TCP checksums and sequence numbers, and loops back as three receives |
| Health and recovery | T2 | A reset-for-recovery syndrome → `Recover` → firmware reset → reload; a stopped heartbeat reported once; a syndrome without RFR reported once; the firmware taking the NIC interface away mid-command; recovery without the software reset (the ignored wait reported); a device gone for good |
| Ordering and surprise removal | T2 | `tests/audit.rs`: `probe::audit::fences` and `audit::sync` over bring-up, a queue pair, a frame each way, a page request and its return, queue teardown and HCA teardown, and an LSO send, against `MLX5`: both empty. A `probe::Removal` at every one of the 71 register accesses of attach → enable → open → UAR → async EQ → completion EQ → resources → TX/RX queues → TIR → receive steering → port start → first send: every run ends `Gone` or `Ok` with no read lost; none panics or hangs |
| Whole stack | T2+ | `mlx5_wasm_demo` under `wasmtime`: bring-up, a page request served while ALLOC_PD waits, receive steering and the port started, a frame out and back in through the L2 table, a health syndrome and recovery, teardown with every page returned |

Counts: 74 unit tests, 44 integration tests (audit 4, bring-up 14,
data path 8, faults 6, port 4, properties 2, steering 6), 3 model tests,
21 Kani harnesses (`scripts/kani.sh -p mlx5`). The audit found two sync
gaps while the crate was written (the zeroed command queue page and the
CQ doorbell record were not synced for the device); both are fixed and
the audit is their regression test. The removal sweep over steering and
the port found a vanished device reported as `NotReady` after the vport
MTU command whose result Linux ignores; fixed, the sweep is its
regression test.

### Control-future sizes

`size_of_val` over `ZeroMmio`, `HostDma<Vec<u8>>`, `NopHal` and the
model's `RegionPool` (`tests/audit.rs`, `control_futures_are_send`; all
`Send`):

| Future | Bytes |
|--------|-------|
| `enable` | 696 |
| `open` | 576 |
| `alloc_uar` | 408 |
| `start_async_events` | 504 |
| `create_eq` | 472 |
| `create_eth_resources` | 552 |
| `create_tx_queue` | 656 |
| `create_rx_queue` | 640 |
| `create_tir` | 424 |
| `create_rqt` | 440 |
| `create_rss_tirs` | 656 |
| `create_rx_steering` | 672 |
| `start_port` | 464 |
| `exec` (one command) | 376 |
| `settle_pages` | 344 |
| `teardown` | 520 |
| `recover` | 520 |

## Performance

The data path is allocation-free, branch-light and `#[inline]`: a send is
three 16-byte segment writes, a byte patch, two fences, a 4-byte record
store and one 64-bit doorbell store; a completion is one ownership-byte
load, a fence and a 64-byte read. `benches/datapath.rs` (transmit + reap,
receive + re-post, against `NopHal` + `ArrayMmio` + `HostDma`) compiles in
every gate; numbers have not been measured.

## Integrating

See the "Wiring it into a kernel" block in `src/lib.rs`. In short: the
embedder supplies BAR0, one 4 KiB command page, a mailbox arena of
`mailbox_bytes(MIN_BLOCKS_PER_SLOT)` (32 KiB), a `PagePool` of 4 KiB
device-reachable pages (the firmware asks for tens to thousands), and
per-queue ring buffers. Vector 0 → `ctrl.service()` (+ `settle_pages`);
completion vectors → `eq.drain()` and the queues' `reap`/`receive`,
`rearm`; a timer → `HealthMonitor::poll` at the returned deadline.

## Known gaps

* Steering covers Linux's L2 table and outer traffic-type classifier
  only: no VLAN table (VLAN filtering), promiscuous table, inner (tunnel)
  classifier, aRFS, ethtool rules, IPsec types, flow counters or MPFS
  (`SET_L2_TABLE_ENTRY` on multi-host adapters). The flow-table
  capabilities (`max_ft_level`, `log_max_ft_size`) are not queried.
* RSS: the key and indirection table are fixed at creation (no
  MODIFY_TIR / MODIFY_RQT), symmetric hashing and XOR8 are not offered.
* No vport promiscuous / address-list modification, no counters; local
  loopback is not disabled (`mlx5_nic_vport_update_local_lb()`).
* SET_DRIVER_VERSION is not sent.
* `handle_hca_cap()` edits only the fields listed under `apply_linux_edits`;
  the ATOMIC, ODP, RoCE, general-2 and port-selection capability pages are
  not set.
* Send queues need `wqe_inline_mode` NOT_REQUIRED, or VPORT_CONTEXT with
  minimum NONE (ConnectX-4 Lx and later); ConnectX-4 (L2 inline) is
  refused. LSO is plain TCP (no tunnel LSO, no UDP segmentation); no VLAN
  insertion, MPWQE, BlueFlame write-combining or timestamps.
* Receive is the legacy cyclic RQ with one buffer per WQE: no striding RQ,
  CQE compression, LRO/SHAMPO or XDP.
* Commands are polled; the command EQ and event mode are not used. Only
  two command slots are used (Linux uses up to 31 concurrently).
* Mailbox block signatures are not computed (Linux disables checksums too).
* Page management in VHCA_ID mode (`icm_mng_function_id_mode`), SR-IOV /
  VF page requests, embedded-CPU functions, fast/forced teardown, crash
  dumps, the firmware tracer and devlink reporters are not implemented.
* The firmware reset is issued without Linux's VSC semaphore (see
  Decisions); `pci_channel_offline()` is the caller's.
* Not run on hardware: the steering layout follows the PRM structures in
  `mlx5_ifc.h` and Linux's commands, but only the model has executed it.
