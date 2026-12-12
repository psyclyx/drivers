# pure-ice

A pure, verified, `no_std` driver for Intel's E800 Ethernet family: the
E810 (C and XXV), the E822/E823 SoC MACs, the E825 and the E830/E835. The
E800 is a firmware device: VSIs, the embedded switch, the Tx scheduler,
queue creation and the packet pipeline (loaded from a DDP package) are all
admin queue commands; the registers left to the host are the control
queues, resets, interrupt routing, the Rx queue contexts and the
doorbells. This crate is that host side, from Linux
`drivers/net/ethernet/intel/ice/` (and the `libie` admin queue header it
shares with i40e and idpf), without the kernel: `#![no_std]`,
`#![forbid(unsafe_code)]`, no allocation, no locks, no interior
mutability. Model-only (QEMU has no E800): `pure-ice-model` is an E810,
E823 or E830 PF with a minimal firmware behind its admin queue.

## Scope

| Area | Implemented |
|------|-------------|
| Identity | `ice_pci_tbl` (49 ids): `ice_set_mac_type()` → E810, generic (E822/E823), generic 3K (E825), E830/E835; `MacInfo` rows (expected API 1.5 / 1.7, ring limit 8160 / 8096, package segment and signature type, link status length, sideband); `Features` from `ice_init_feature_support()`'s id/MAC part (DSCP, PHY_RCLK, MBX_LIMIT, GCS, TXTIME); the E822 "SI default" id is refused (`ICE_MAC_UNKNOWN`) |
| Reset | `ice_pf_reset()` (global reset in progress → `ice_check_reset()` instead; `PFGEN_CTRL.PFSWR` and its self-clear), `ice_check_reset()` (`GLGEN_RSTAT.DEVSTATE` under the `GLGEN_RSTCTL.GRSTDEL` bound, `GLNVM_ULD` loads), `ice_reset(CORER/GLOBR)` via `GLGEN_RTRIG`; reset warnings from `PFINT_OICR.GRST` fail the controller until rebuilt |
| Control queues | `ControlQueue` for the admin queue and the PF mailbox (`ADMINQ`/`MAILBOXQ` register sets): ring init (`ice_cfg_cq_regs()` with the base read-back), receive buffers posted and re-posted, `ARQT = len - 1`, shutdown, `ice_check_sq_alive()`; sync `submit`/`poll` (head-based completion as `ice_sq_done()`, response length checked) and `receive` (events with their message, `ERR` reported); error indication clearing (`VFE`/`OVFL`/`CRIT`); the async `command` wrapper with Linux's 1 s bound and critical-vs-timeout distinction; the admin init retry ladder on firmware errors (`ICE_CTL_Q_ADMIN_INIT_TIMEOUT`) with Queue Shutdown between tries |
| Commands | Get Version + `ice_aq_ver_check()`, Queue Shutdown, Request/Release Resource (NVM, global config lock with its in-progress/done states, the owner's-timeout poll of `ice_acquire_res()`, the retrying release), List Device/Function Capabilities (`ice_parse_common_caps()` and the device/function parts, port-limited recalculation), Clear PF Configuration, Clear PXE Mode, Manage MAC Read, Get Switch Configuration (paged), NVM Read of Shadow RAM (sector-chunked, under the NVM lock), Query Scheduler Resources, Get Default Topology, Add/Delete Scheduler Elements, Get Link Status (LSE on/off, V1/V2 lengths), Set Event Mask, Set MAC Configuration, Add/Free VSI, Add Switch Rules, Add/Disable Tx LAN Queues, Download Package, Get Package Info List, Upload Section, Update Package, Get/Set VLAN Mode, Set Port Parameters, Get/Add Recipe, Get/Set RSS LUT and key, Get PHY Capabilities, Set PHY Configuration, Restart Autonegotiation |
| DDP package | `wire::ddp`: `ice_verify_pkg()` plus bounds checks on every table Linux trusts (device, NVM and buffer tables, signing segments), `ice_find_seg_in_pkg()`, section enumeration with `ice_pkg_enum_section()`'s validation, the metadata section, `ice_chk_pkg_version()`, the NVM compatibility check, the download order of `ice_download_pkg_with_sig_seg()` / `ice_dwnld_cfg_bufs()` including the held-back "hunk" that carries the last flag and the metadata-buffer stop, Get Package Info List and `ice_get_ddp_pkg_state()`; `Controller::load_package` takes the global config lock (or finds the work done), retries signature refusals five times 20 ms apart, maps firmware errors with their offset and info, releases the lock |
| Tx scheduler | Query Scheduler Resources (`max_children` per layer), the default topology, `ice_sched_rm_dflt_nodes()` (leaf first, then the first branch bottom-up), `ice_sched_get_vsi_layer()` / `_qgrp_layer()`, the PF VSI's branch on TC 0 (one generic node per layer from the software entry point to the queue-group layer, default bandwidth), LAN queues as leaves of that group; `vsi_child_nodes()` (`ice_sched_calc_vsi_child_nodes()`) as a pure function |
| VSI and switch | `ice_vsi_init()`'s PF context (`ice_set_dflt_vsi_ctx()`, VEB loopback, the contiguous Rx queue map, RSS options, security section valid), the physical port from Get Switch Configuration, unicast and broadcast MAC filters as Tx lookup rules (`ice_fill_sw_rule()` / `ice_fill_sw_info()`) |
| Queue contexts | the packed bit-string codec of `pack_fields()` with Linux's `ice_rlan_ctx_fields[]` and `ice_tlan_ctx_fields[]`; `ice_setup_rx_ctx()` (128-byte base, `dbuf`, 32-byte descriptors, CRC strip, `l2tsel`, `rxmax = min(max_frame, 5 × buf)`, threshold, prefetch) into `QRX_CONTEXT(0..8, q)`, `QRXFLXP_CNTXT` (`RXDID_FLEX_NIC`, priority 3, timestamp), `QRX_CTRL.QENA_REQ`/`QENA_STAT`; `ice_setup_tx_ctx()` through Add Tx LAN Queues |
| Data path | Tx data descriptors (`ice_build_ctob()`: command, header offsets, size, `L2TAG1`), chunking on 4 KiB read boundaries (`ICE_MAX_DATA_PER_TXD_ALIGNED`), checksum offload (`IIPT`, `L4T`, lengths in words/dwords), TSO context descriptors, completion on `DTYPE_DESC_DONE`, the `ice_xmit_frame_ring()` slack; Rx 32-byte flexible NIC write-backs (`DD`, `EOF`, `RXE` drop, checksum verdict, `L2TAG1P`, RSS hash, packet type), the tail rounded down to 8 as `ice_release_rx_desc()` does; queue state for moving queues (`QueueState`, `from_parts`) |
| Interrupts | `ice_ena_misc_vector()` (`PFINT_OICR_ENA`), `ice_ena_ctrlq_interrupts()` (other causes, admin queue and mailbox on the misc vector), ITR granularity (`ice_cfg_itr_gran()`), queue routing (`QINT_TQCTL`/`QINT_RQCTL`), `ice_irq_dynamic_ena()`; `IrqHandle::take_irq` reads `PFINT_OICR` (and the reset type) with no `hal`, `irq::classify` is `ice_misc_intr()`'s decisions (control queues, reset warning, MDD, VFLR, aux errors, PF reset request) |
| Link | `ice_init_link_events()` (event mask, LSE on), link status decode (up, 10M–200G speed, pause), link status events consumed by `Controller::service` (`__ice_clean_ctrlq()`, `ICE_DFLT_IRQ_WORK` per pass) |
| VLAN mode | `ice_post_dwnld_pkg_actions()` → `ice_set_vlan_mode()` under the global configuration lock after a download: `ice_pkg_get_supported_vlan_mode()` (Upload Section of the Rx parser metadata init table, `ICE_META_VLAN_MODE_BIT`), `ice_fw_supports_dvm()` (Get VLAN Mode answers), then `ice_set_dvm()` (Set VLAN Mode with Linux's DVM parameters, `ice_dvm_update_dflt_recipes()` as Get/Add Recipe read-modify-write of the three default recipes, `ice_aq_set_port_params()` with `DOUBLE_VLAN_ENA`, `ice_set_dvm_boost_entries()`: the package's `BOOST_MAC_VLAN_DVM`/`_SVM` labels found by `ice_init_pkg_hints()`, their boost TCAM entries rewritten by `ice_set_key()` and sent by Update Package), falling back to `ice_set_svm()`; `ice_post_pkg_dwnld_vlan_mode_cfg()` caches the mode on every load. In DVM the VSI context leaves both tags in the packet and accepts the outer (0x8100) on transmit (`ice_set_dflt_vsi_ctx()`), the Rx context has `L2TSEL = 0`, and Tx queues insert the tag from the context descriptor's `L2TAG2` (`ICE_TX_RING_FLAGS_VLAN_L2TAG2`) |
| RSS | `ice_vsi_set_rss_params()` / `ice_vsi_cfg_rss_lut_key()` when RSS is on (package loaded, RSS capability): the PF table (`ICE_LUT_PF`, 2048 entries, its size checked against the capability as `__ice_aq_get_set_rss_lut()` does) filled by `ice_fill_rss_lut()` over `rss_size` queues (`Config::rss_queues`, at most the VSI's queues and `BIT(rss_table_entry_width)`), the 52-byte key from `Config::rss_key`; Set/Get RSS LUT and key for caller tables (`ice_set_rss_lut()`, `ice_set_rss_key()`, `ice_get_rss_*()`); a refused table leaves the VSI up, as Linux ignores the result |
| PHY | `ice_init_link()` / `ice_open_internal()` as `Controller::configure_link`: `ice_init_nvm_phy_type()` (topology without media), `ice_update_link_info()`, `ice_init_phy_user_cfg()` (default configuration on API 1.7.3+, else topology with media; lenient mode; FEC and flow control from the capabilities unless `Config::link` asks), `ice_phy_cfg()` (active configuration compared by `ice_phy_caps_equals_cfg()`; else built by `ice_copy_phy_caps_to_cfg()`, `ice_update_phy_type()` for the requested speeds, `ice_cfg_phy_fec()` with its own capability read and the subset fallback, `ice_cfg_phy_fc()`, `AUTO_LINK_UPDT` and the link enable; `EMODE` is success); without media `ice_set_link(false)`; `Controller::set_link` is Restart Autonegotiation |

## Linux files covered

`ice_controlq.c`/`.h`, `ice_adminq_cmd.h`, `include/linux/net/intel/libie/adminq.h`,
`ice_common.c` (init, reset, resources, capabilities, link, queue
contexts, LAN queues, port parameters, PHY capabilities and
configuration, RSS commands), `ice_main.c` (probe order, misc interrupt,
control queue servicing, link events, `ice_init_link()`,
`ice_init_phy_user_cfg()`, `ice_phy_cfg()`, RSS table fill),
`ice_base.c` (Rx/Tx queue setup, interrupt routing), `ice_lib.c` (VSI
context, flexible descriptor profile, features, RSS parameters,
`ice_set_link()`), `ice_vlan_mode.c` (all of it but the switch
software's protocol ids), `ice_flex_pipe.c` (`ice_set_key()`, DVM boost
entries), `ice_sched.c` (resources, default topology, VSI branch),
`ice_switch.c` (switch configuration, MAC rules, recipe get/add and
`ice_update_recipe_lkup_idx()`), `ice_nvm.c` (Shadow RAM reads, NVM
mode), `ice_ddp.c`/`.h` (package format, download, labels and boost
TCAM hints, the package buffer builder, Upload Section, Update Package),
`ice_flex_type.h`, `ice_lan_tx_rx.h`, `ice_txrx.c`/`.h`, `ice_txrx_lib.c`,
`ice_hw_autogen.h`, `ice_devids.h`, `ice_type.h`, `ice.h`.

## Layout and ownership

| Module | Contents |
|--------|----------|
| `regs` | BAR0 registers with `ice_hw_autogen.h` names and bitfields, one `hw::regs!` map (`ICE`; interrupt routing and ITR rows `unordered`), `CqRegs` for the admin queue and mailbox |
| `wire` | `aq` (descriptor, flags, opcodes, return codes, Get Version, resources), `caps`, `ctx` (packed contexts), `ddp`, `sched`, `vsi` (VSI context, switch configuration, MAC rules), `txq`, `link`, `nvm`, `desc` (LAN descriptors), `vlan` (VLAN mode, port parameters, recipes, metadata init, labels, boost TCAM updates), `rss` (LUT types, key, default table), `phy` (capabilities, configuration, FEC/flow control, PHY type speeds, restart): pure encode/decode, also what the model uses |
| `cq` | `ControlQueue<D>`: sync primitives over two caller buffers |
| `ctrl` | `Controller<M, D>`, `Config`, `Timeouts`, `Retries`, `State`, `Detected`, `Vsi`, `Service`; `ctrl::vlan` (the post-download VLAN mode), `ctrl::rss`, `ctrl::phy` (`LinkPolicy`, `LinkSetup`): more `impl Controller` blocks over the same admin queue |
| `tx` / `rx` | `TxQueue<M, D>`, `RxQueue<M, D>` over `hw::DescRing` |
| `irq` | `IrqHandle<M>`, `Irq`, `IrqEvents`, `classify`, routing values |
| `quirks` | ids, `MacType`, `MacInfo`, `Features`, `board_for` |
| `error` | one `hw::errors!` table |

Values and contexts:

* **control**: `Controller<M, D>` owns the register handle, the admin
  `ControlQueue<D>` (ring + one command buffer; ring + event buffers),
  the lifecycle state, `Detected` (firmware and API versions, NVM
  version, capabilities, port, scheduler shape, MAC, link, package) and
  the PF `Vsi` (number, queues, scheduler nodes, rule indices). Its
  `async fn`s take `&mut self`; the admin queue takes one command at a
  time (Linux holds `sq_lock` across the wait), so the borrow is the
  exclusion. `submit_command`/`poll_command`/`response` are the sync
  primitives an IPC embedder drives; `service` consumes events and never
  waits.
* **mailbox**: a second `ControlQueue<D>` over `MAILBOXQ`, started with
  the controller's register handle, owned wherever VF messages are
  handled.
* **data**: `TxQueue<M, D>` (and the scheduler node firmware gave it) and
  `RxQueue<M, D>`, each touching only its doorbell.
* **irq**: `IrqHandle<M>` (`Clone`): `take_irq` reads `PFINT_OICR` with no
  `hal`; the owner applies the `Irq` with `Controller::on_irq` and calls
  `service` when `control_queues` is set. Queue vectors have no cause
  register: their handler polls its rings and `rearm_vector`s.
* **the package**: the caller's bytes, borrowed by `load_package`.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::ctx` (packed contexts) | T3 | Kani: `put`/`get` round-trip and leave every other bit alone (every position and width in 8 bytes); both Linux tables disjoint and in bounds; the Rx and Tx contexts round-trip for every value of the fields the driver sets. Proptests: bit-level model of `put`, context round-trips; a unit test pins Linux's setup against the dword layout |
| `wire::aq` | T3 | Kani: descriptors round-trip; `with_buffer` carries address, length, `BUF`, `LB` exactly above 512; return codes round-trip and ignore the firmware byte; `ice_aq_ver_check()` refuses only newer majors; resource grants follow `ice_aq_req_res()` (status field for the global lock). Proptests |
| `wire::ddp` | T3 | Kani: an accepted section lies inside its buffer past the header; `Package::parse` is total on short blobs and names segments inside them; version check is exactly 1.3. Proptests: arbitrary blobs never panic and plan only whole buffers; unsigned packages send every plain buffer with one last flag; unit tests of the signed hunk order, refusals, `ice_get_ddp_pkg_state()` |
| `wire::sched` | T3 | Kani: VSI layer between entry point and queue-group layer (5 and 9 layers); child nodes hold their queues; default-node removal spares root and TCs and deletes the leaf first. Proptests |
| `wire::vlan` | T3 | Kani: `ice_gen_key_word()` refuses overlapping masks and encodes every bit as Linux's four two-bit codes; the boost update buffer is valid with exactly the Rx and Tx sections, 4-aligned, each holding the entry with only the first key byte pair rewritten; `ice_update_recipe_lkup_idx()` changes one lookup (and its mask) and nothing else; VLAN mode parameters round-trip and Linux's DVM/SVM sets are valid. Proptests; unit tests pin the metadata-init request, the key word example of Linux's comment, the default recipe updates |
| `wire::rss` | T3 | Kani: `rss_size` is in 1..=min(queues, entry width, 256) and every default entry names one of them; LUT flags round-trip for every type and global index. Proptests |
| `wire::phy` | T3 | Kani: a single known PHY type has exactly one speed, two words or several bits none; a configuration copied from capabilities compares equal; `ice_cfg_phy_fc()` touches only the pause bits and reads back its mode; `ice_phy_cfg()`'s configuration advertises only baseline PHY types (all when none match), FEC options within the baseline's, the requested flow control, automatic link update and exactly the requested link enable. Proptests (round-trips, the same properties over random inputs); unit tests pin Linux's speed table |
| `wire::desc`, `rx::dbuf`, `wire::link`, `wire::vsi`, `wire::caps`, `wire::nvm`, `irq::classify`, `cq::Geometry` | T3 | Kani: Tx data descriptors round-trip with `DTYPE` 0; context descriptors round-trip (TSO and the outer tag independently); the VSI context round-trips in SVM and DVM; chunks never exceed 16 KiB − 1; offsets encode exactly their lengths; `dbuf` exact; speeds round-trip; `order_base_2` is the ceiling log for every `u16`; PF/VSI arithmetic; Shadow RAM reads stay in a sector; `ice_misc_intr()` requests a PF reset only for unhandled PCI/ECC; valid geometries fit. Proptests |
| `cq::ControlQueue` | T2 | unit tests (geometry, start, one-at-a-time, completion on head, event re-post); scenario tests against the model's firmware: timeouts, critical errors, the retry ladder, overflow, the mailbox |
| `ctrl::Controller` | T2 | 64 scenario tests against the model (E810, E823 with a 5-layer scheduler, E830): bring-up, discovery, package (unsigned, signed, signature retries, busy lock, preloaded, malformed, wrong segment), the VLAN mode (DVM with its recipes, port and boost entries; a package or firmware without DVM; the SVM fallback and its failure; the mode refused outside the post-download window; another function's package read, not configured; forgotten on a global reset), RSS (default table and key, the queue bound, caller tables, refused sizes and VSIs, safe mode, an ignored refusal), the PHY (link down until configured, unchanged on a repeat, set_link, restart without configuration refused, speeds the partner lacks, FEC and flow control requests and the FEC fallback, no media, the default-configuration report mode and lenient mode on API 1.7.3, `EMODE`), VSI branch and filters, queues in firmware and hardware, link events through the misc vector, global reset and rebuild, shutdown; faults (hung and critical firmware, command refusals, stuck PF reset, global reset at probe, blank NVM, stuck Rx queue, PHY firmware loading, vanish, reset warning) |
| `tx`, `rx` | T2 | unit tests over `ArrayMmio`; scenario tests: frames each way, VLAN insertion (`L2TAG1` in SVM, the context descriptor's `L2TAG2` in DVM), TSO context, jumbo frames over buffers, filtering, the tail's 8-alignment, loopback and queue interrupts, moving queues between contexts |
| fences and syncs | T2 | `tests/audit.rs`: `probe::audit::fences` and `audit::sync` against `ICE` over bring-up, a frame each way, an event, teardown (E810 and E830): no findings |
| surprise removal | T2 | `tests/audit.rs`: `Removal` at every one of the 274 (E810) / 250 (E823) register accesses of a bring-up to link (now with the VLAN mode, RSS and the PHY configuration): every run ends `Gone` or `Ok` with no read lost. The sweep found one bug: a command whose poll saw the device gone stayed in flight, so the next command (after an ignored release) reported `CommandInFlight` instead of `Gone`; the command is now abandoned on any poll error |

Counts: 77 unit tests (30 of them proptests), 64 integration tests, 2
model tests, 36 Kani harnesses (`scripts/kani.sh -p ice`). wasm32 and
`*-unknown-none` builds in the gate; `ice_wasm_demo` runs under wasmtime.

## Control-future sizes

`size_of_val` over `NopHal`/`ZeroMmio`/`HostDma` (`tests/send.rs`):
`reset` 1088 B, `discover` 1160 B, `load_package` 1712 B (with the VLAN
mode), `add_vsi` 816 B (with RSS), `start_tx_queue` 640 B, `command`
440 B, `configure_link` 696 B, `configure_rss` 544 B. Command buffers
never live in a future: responses are parsed straight out of the DMA
buffer through `cq::Window` (a `ByteSource`), and requests are small
arrays, the caller's package bytes, or `cq::Data::Gen` (a 4 KiB section
request, a 2 KiB RSS table) generated into the command buffer.

## Performance

The data path is a `DescRing` per queue: one 16-byte descriptor per
chunk, a fence and one doorbell store per batch; completion is one byte
load and a compare; Rx is one 16-bit load of `status_error0`, a fence and
a 32-byte read. `benches/datapath.rs` (transmit + reclaim, receive +
re-post against `NopHal` + `ArrayMmio` + `HostDma`) compiles in the gate;
numbers not measured this wave.

## Integrating

```text
cfg  = Config::for_pci(PciKey::read_from(&pci_config))?
aq   = ControlQueue::new(ADMINQ, sq_mem, rq_mem, Geometry::ADMIN)?   // 192 + 4 KiB, 192 × (32 + 4 KiB)
ctrl = Controller::new(bar0, aq, cfg)?
ctrl.reset(hal).await?; ctrl.discover(hal).await?
ctrl.load_package(hal, ice_pkg).await?          // the caller's /lib/firmware/intel/ice/ddp/ice.pkg; sets the VLAN mode
ctrl.add_vsi(hal, 0, n).await?                  // with RSS from Config::rss_key / rss_queues
per queue i: TxQueue::new(..); ctrl.start_tx_queue(hal, &mut tx).await?
             RxQueue::new(..); ctrl.configure_rx_queue(hal, &rx)?; rx.refill(..); rx.ring_doorbell(hal);
             ctrl.enable_rx_queue(hal, i).await?; ctrl.map_queue_irq(i, i, vector)?
ctrl.enable_misc_irq(0)?; ctrl.enable_link_events(hal).await?
ctrl.configure_link(hal, true).await?           // PHY capabilities → Set PHY Configuration; the link event follows
misc vector: ev = ctrl.on_irq(handle.take_irq()); if ev.control_queues { ctrl.service(hal)? }; handle.rearm()
```

Without a package Linux runs in "safe mode" (one queue, no RSS); this
driver simply proceeds without `load_package` (the VSI and queues work,
the parser is firmware's default).

## What would lift into a shared Intel family crate

Wave 8 kept each AdminQ in its driver (lane D's i40e has its own). What
is the same and should move once, with its proofs, into `intel-eth` (or a
new Intel admin-queue family crate) in a cohesion pass:

* `wire::aq`: `struct libie_aq_desc`, the flags, `enum libie_aq_err`, Get
  Version, Request/Release Resource and the response helpers — Linux
  already shares these as `libie/adminq.h`;
* `cq::ControlQueue` and `Geometry`: the ring pair, indirect buffers,
  head-based completion, event receive and re-post, error clearing —
  i40e's `i40e_adminq.c` and ice's `ice_controlq.c` are the same protocol
  over different register offsets (`CqRegs`); the `ICE_CQ_INIT_REGS`
  macro and i40e's `i40e_adminq_init_regs()` differ only in names;
* the `command` wrapper's critical-vs-timeout rule and the resource
  acquire/release loops;
* `irq::dyn_ena` and the `GLINT_DYN_CTL`/`PFINT_DYN_CTL` shapes, which
  are near-identical.

Nothing from `intel-eth` was reused: its descriptors, `EERD`/`MDIC`/
`SWSM` protocols and filter encodings are the igb/ixgbe generation's; the
E800 has none of them.

## Known gaps

* The sideband queue (E822/E823/E825 PHY access, PTP) is not started; the
  `MacInfo::sideband` flag says where it would be.
* Double VLAN mode: `ice_change_proto_id_to_dvm()` only renames the
  switch software's protocol ids (no VLAN switch rules are added here),
  so it has no counterpart; VLAN stripping is not enabled (the DVM VSI
  context leaves tags in the packet, as Linux's default does, and the
  `L2TAG2_2ND` Rx field is not decoded). Tunnel boost entries
  (`ice_add_tunnel_hint()`) are not collected. A label naming a boost
  entry the package lacks fails DVM setup (falling back to SVM) where
  Linux would dereference `NULL`.
* RSS hash inputs: `ice_vsi_set_rss_flow_fld()` / `ice_add_rss_cfg()`
  (flow profiles through the host copy of the parser tables,
  `ice_init_hw_tbls()`) are not programmed, so the hashed fields are
  the package's defaults; the key and table are set. The model checks
  and keeps the table and key but does not hash (frames still go to the
  VSI's first queue).
* `ice_init_hw_tbls()` / `ice_fill_blk_tbls()` (the host copy of the
  parser tables), flow director, DCB, LLDP, PTP, SR-IOV/VF handling over
  the mailbox, switchdev, RDMA, XDP: out of scope this wave.
* One VSI (the PF's) on TC 0 with one queue group: at most
  `max_children` of the queue-group layer (8 on the model, more on
  silicon) queue pairs; Linux spreads more queues over several groups
  (`ice_sched_get_free_qparent()`).
* `ice_aq_set_mac_cfg()` sends only the frame size; the Tx timer and flow
  control refresh thresholds it copies from `PRTMAC_*` are not read.
* NVM versions come from Shadow RAM words; Linux reads them from the
  active flash bank (`ice_determine_active_flash_banks()`,
  `ice_get_nvm_ver_info()`), and the option ROM and netlist versions are
  not read.
* The PHY: the NVM's link default override TLV
  (`ice_get_link_default_override()`, `ice_init_link_dflt_override()`,
  `ice_init_phy_cfg_dflt_override()`) is not read, so on firmware with
  link override but without the default configuration report (API
  1.5.2–1.7.2) the override's PHY types, FEC and auto-link-disable and
  total port shutdown are not applied; `ice_check_link_cfg_err()`,
  `ice_check_media_subtask()` (re-configuring when media appears) and
  the module qualification report are the caller's to drive with
  `configure_link`. The model brings the link up only after a
  configuration with the link enabled is applied (automatic link update
  or Restart Autonegotiation), where Linux's probe relies on the same.
* The admin queue takes one command at a time (Linux does too); events
  that firmware completes asynchronously (`ice_aq_wait_for_event()`) are
  only delivered through `service`.
* Linux's `ice_pf_reset()` compares its loop count against
  `ICE_PF_RESET_WAIT_COUNT` alone after looping `ICE_GLOBAL_CFG_LOCK_TIMEOUT
  + ICE_PF_RESET_WAIT_COUNT` times, so a PF reset that never completes is
  reported as success; this driver bounds the wait by the sum and
  reports expiry.
* The model's firmware completes commands as soon as `ATQT` moves and
  delivers Rx frames to the VSI's first queue only (no RSS hashing, no
  checksum verification beyond flagging IPv4).
