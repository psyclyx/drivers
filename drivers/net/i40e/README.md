# pure-i40e

A pure, verified, `no_std`, `#![forbid(unsafe_code)]` driver for Intel's
40 GbE family: X710, XL710, XXV710 (`I40E_MAC_XL710`) and the X722 MAC
(`I40E_MAC_X722`). It carries the hardware knowledge of Linux
`drivers/net/ethernet/intel/i40e/` without the kernel: the PF reset and
its global-reset handling, the Admin Queue to the port's firmware, the
Host Memory Cache that holds queue contexts in host memory, the switch's
main VSI, the LAN descriptor rings and the interrupt plumbing.

An i40e port is run by firmware. The driver's side is the host half of
each conversation (wave-8 rule for firmware-protocol drivers): the
command ring and event ring in caller memory, the context backing pages
it lends the device, and the register-level reset, queue enables and
tails. `pure-i40e-model` emulates a minimal firmware behind those rings.

## Scope

* **Reset** (`i40e_clear_hw()`, `i40e_pf_reset()`, `i40e_pf_loop_reset()`,
  `i40e_handle_resets()`, `i40e_check_recovery_mode()`): every PF
  interrupt and queue left by a previous owner stopped (with the Tx
  pre-disable warning), a global reset in progress waited out (bound from
  `GLGEN_RSTCTL.GRSTDEL`), firmware's configuration load awaited
  (`GLNVM_ULD`), the PF reset requested and awaited (or a global reset that
  starts meanwhile followed), retried for 10 s; firmware recovery mode and
  repeated EMP resets refused; PXE single-descriptor mode cleared; port
  and PF number (`ARI`), shadow RAM size, blank NVM refused.
* **Admin Queue** (`i40e_adminq.c`): both rings and their buffers in
  caller memory; a sync `submit`/`poll` pair (one command outstanding, as
  `asq_mutex` makes it in Linux; completion by `ATQH` reaching the tail),
  the `async` `admin`/`command` wrappers with the `ATQCRIT` check on a
  timeout; indirect buffers sent or received (`BUF`/`LB`/`RD`); the ARQ:
  elements taken, messages copied, buffers re-posted, `ARQT` moved.
  `init_adminq` retries `get_version` with `i40e_resume_aq()`, derives
  `hw->caps` (`i40e_set_hw_caps()`), reads the NVM version/EETRACK/OEM
  words, refuses a newer major API and releases the NVM resource
  pre-emptively.
* **Discovery**: `list_func_capabilities` (40 records, once more with
  firmware's size on `ENOMEM`) parsed as `i40e_parse_discover_capabilities()`
  does (FCoE off in NPAR/Flex-10); `clear_pxe_mode`; `mac_address_read`
  (LAN and port addresses, invalid address refused).
* **NVM** (`i40e_nvm.c`): word reads through `GLNVM_SRCTL` or the Admin
  Queue (X722's `AQ_SRCTL_ACCESS`), the NVM resource around them when
  firmware requires it (API 1.5+), `EBUSY` waited out, the release retried
  on timeouts; buffer reads in pieces that never cross a 4 KiB sector; the
  software checksum (`0xBABA` minus the sum, less the checksum word and
  the VPD and PCIe alternate modules).
* **HMC** (`i40e_hmc.c`, `i40e_lan_hmc.c`): the FPM layout from
  `GLHMC_*OBJSZ`/`LANQMAX` (`i40e_init_lan_hmc()`), the direct model's
  segment descriptors over one caller buffer, the FPM bases and counts
  (`i40e_configure_lan_hmc(DIRECT_ONLY)`), the LAN Tx/Rx queue contexts as
  packed bit strings (Linux's `i40e_hmc_*q_ce_info[]` tables row for row)
  written into the backing pages, shutdown.
* **Switch and VSI**: `get_switch_config` walked to the end (MAC, main VSI,
  main VEB SEIDs), PF 0's switch promiscuous bit (with the 802.1ad tags on
  API 1.7+; `ESRCH` tolerated), the main VSI's parameters
  (`get_vsi_parameters`), its queue map for `queue_pairs` contiguous
  queues on TC0 (`i40e_vsi_setup_queue_map()`) and VLAN stripping off
  (`update_vsi_parameters`), `set_phy_int_mask` (link, media, module
  events only), link status with status events on.
* **LAN queues**: `i40e_configure_tx_ring()` (context with head write-back,
  the VSI's queue set, `QTX_CTL`), `i40e_configure_rx_ring()` (16-byte
  descriptors, `dbuff`, `rxmax`, CRC strip, `l2tsel`, prefetch,
  `QRX_TAIL` cleared), start (Rx then Tx, `QENA_REQ`/`QENA_STAT`, the
  `GLLAN_TXPRE_QDIS` warning, `QTX_HEAD` cleared) and stop (`i40e_down()`
  with the 50 ms gap); the minimum TSO MSS (`I40E_REG_MSS`).
* **Filters and promiscuous modes**: the NVM's default filter removed at
  switch setup (`i40e_rm_default_mac_filter()`, both forms); the caller's
  filter list (`Filter`: address, VLAN or any, state) pushed by
  `sync_filters` as `i40e_sync_vsi_filters()` does: removes then adds in
  `add_macvlan`/`remove_macvlan` batches of one Admin Queue buffer
  (256 elements), built in place in the send buffer; per-element
  outcomes (`match_method` `MM_ERR_NO_RES` → `Failed`), `ENOENT` on
  remove tolerated, multicast with `USE_SHARED_MAC`, broadcast as the
  broadcast promiscuous bit (per VLAN with `bc_promisc_on_vlan`);
  overflow promiscuous mode entered when firmware runs out and left below
  three quarters of the count; `IFF_ALLMULTI` as multicast promiscuous,
  `IFF_PROMISC` (or overflow) through `i40e_set_promiscuous()`: default
  VSI with a main VEB outside MFP mode, else unicast (receive-only on API
  1.5+) and multicast promiscuous.
* **RSS** (`i40e_pf_config_rss()`, run by `setup_switch` when the
  function has RSS, its failure ignored as Linux does): Linux's default
  packet types added to `PFQF_HENA` (the expanded set on X722),
  `PFQF_CTL_0.HASHLUTSIZE` for the 512-entry table, the key and
  `i40e_fill_rss_lut()`'s round robin over the RSS queue count
  (`i40e_sw_init()`'s sizing). X722 (`I40E_HW_CAP_RSS_AQ`) sends
  `set_rss_key`/`set_rss_lut` (PF table); XL710 writes `PFQF_HKEY`/
  `PFQF_HLUT`. The hash enables and table size go through firmware's
  `rx_ctl_reg_read`/`write` on API 1.5+ (not X722), `EAGAIN` retried for
  5 ms, then the register (`i40e_read_rx_ctl()`/`i40e_write_rx_ctl()`).
  `set_rss` replaces key and/or table later (ethtool `-X`/`-K`); the key
  is `Config::rss_key` (Linux's is random: callers should fill it).
* **Data path**: `TxQueue` (data and TSO context descriptors, checksum
  offload fields, VLAN insertion, `i40e_tx_map()`'s page-aligned 12 KiB
  split, completion by head write-back), `RxQueue` (16-byte descriptors,
  `DD`/`EOF`, multi-buffer frames, `RXE` drops, VLAN tag, RSS hash when
  `FLTSTAT` says so, checksum verdict from `L3L4P`/`IPE`/`L4E`/`EIPE`).
* **Interrupts**: `i40e_enable_misc_int_causes()`, the MSI-X queue cause
  lists (`PFINT_LNKLSTN`, `QINT_RQCTL`/`TQCTL`, ITR, rate) or the MSI/legacy
  list on vector 0, `DYN_CTL` enables; `IrqHandle::take_irq` is
  `i40e_intr()`'s decision (`ICR0` read-to-clear, deferred causes masked,
  reset type, HMC error registers) with no `hal`; `on_irq` records the
  pending work; `service` is `i40e_clean_adminq_subtask()` (queue error
  latches, up to 66 events, link events re-read with status events on,
  `ADMINQ` re-enabled) and returns its next deadline.

### Linux files covered

| File | What |
|------|------|
| `i40e_adminq.c`, `i40e_adminq.h` | all of it but the NVM-update state machine and the async/postponed command details |
| `i40e_adminq_cmd.h`, `include/linux/net/intel/libie/adminq.h` | the descriptor, flags, return codes, and the command structures listed above |
| `i40e_common.c` | `i40e_set_mac_type()`, `i40e_init_shared_code()`, `i40e_pf_reset()`, `i40e_clear_hw()`, `i40e_clear_pxe_mode()`, `i40e_pre_tx_queue_cfg()`, the `i40e_aq_*()` builders used, `i40e_parse_discover_capabilities()`, `i40e_aq_get_link_info()`, `i40e_prepare_add_macvlan()`, `i40e_aq_add_macvlan()`, `i40e_aq_remove_macvlan()`, `i40e_aq_set_vsi_unicast_promiscuous()`, `i40e_aq_set_vsi_multicast_promiscuous()`, `i40e_aq_set_vsi_broadcast()`, `i40e_aq_set_vsi_bc_promisc_on_vlan()`, `i40e_aq_set_default_vsi()`, `i40e_aq_clear_default_vsi()`, `i40e_aq_get_set_rss_key()`, `i40e_aq_get_set_rss_lut()`, `i40e_aq_rx_ctl_read_register()`, `i40e_aq_rx_ctl_write_register()`, `i40e_read_rx_ctl()`, `i40e_write_rx_ctl()` |
| `i40e_main.c` | `i40e_pci_tbl`, `i40e_probe()`'s hardware half, `i40e_handle_resets()`, `i40e_get_capabilities()`, `i40e_setup_pf_switch()`, `i40e_add_vsi()` (main VSI), `i40e_vsi_setup_queue_map()`, `i40e_configure_tx_ring()`, `i40e_configure_rx_ring()`, `i40e_vsi_configure_msix()`, `i40e_configure_msi_and_legacy()`, `i40e_enable_misc_int_causes()`, `i40e_up_complete()`, `i40e_down()`, `i40e_intr()`, `i40e_clean_adminq_subtask()`, `i40e_shutdown_adminq()` path, `i40e_rm_default_mac_filter()`, `i40e_config_netdev()`'s filters, `i40e_sync_vsi_filters()`, `i40e_aqc_add_filters()`, `i40e_aqc_del_filters()`, `i40e_update_filter_state()`, `i40e_aqc_broadcast_filter()`, `i40e_set_promiscuous()`, `i40e_sw_init()`'s RSS sizes, `i40e_pf_config_rss()`, `i40e_config_rss()`, `i40e_config_rss_aq()`, `i40e_config_rss_reg()`, `i40e_fill_rss_lut()` |
| `i40e_hmc.c`, `i40e_hmc.h`, `i40e_lan_hmc.c`, `i40e_lan_hmc.h` | the direct model end to end, the context tables and writers |
| `i40e_nvm.c` | `i40e_init_nvm()`, acquire/release, SRCTL and AQ reads, the checksum |
| `i40e_txrx.c`, `i40e_txrx.h`, `i40e_txrx_common.h`, `i40e_type.h` | descriptors, `i40e_tx_map()`, `i40e_tso()`/`i40e_tx_enable_csum()` field encodings, head write-back, `i40e_clean_rx_irq()`'s descriptor handling |
| `i40e_register.h`, `i40e_devids.h` | the registers and ids used |
| `include/linux/net/intel/libie/pctype.h` | the hash-enable packet types |

## Layout and ownership

| Module | Owns / is |
|--------|-----------|
| `regs` | the `hw::regs!` map `I40E` (Linux names without `I40E_`; interrupt plumbing `unordered`) |
| `wire::aq`, `wire::cmd` | the Admin Queue descriptor and the command builders/decoders (pure) |
| `wire::hmc` | `set_bits`/`get_bits` and the Tx/Rx queue context codecs (pure) |
| `wire::filter`, `wire::rss` | MAC/VLAN elements, promiscuous-mode commands; RSS key/table commands, Rx-control commands, hash enables, `i40e_fill_rss_lut()`, RSS sizing (pure) |
| `wire::tx`, `wire::rx` | LAN descriptors (pure) |
| `adminq::AdminQueue<D>` | the ATQ ring, its indirect buffer, the ARQ ring and buffers; sync primitives |
| `hmc::LanHmc<D>` | the backing pages; layout, segment descriptors, context writes |
| `ctrl::Controller<M, D>` | BAR0, the `AdminQueue`, the `LanHmc`, the main VSI, the link, `Detected`, `Pending`, the VSI's `FilterMode` (overflow latch, threshold, Rx mode); `ctrl::filter` and `ctrl::rss` are its filter and RSS methods |
| caller | the filter list (`[Filter]`): Linux's `mac_filter_hash`, states written back by `sync_filters` |
| `tx::TxQueue<M, D>`, `rx::RxQueue<M, D>` | one ring each (plus the head write-back word) and a tail register |
| `irq::IrqHandle<M>` | a register handle and the wiring; `take_irq(&self)` |

`Controller::new` takes the Admin Queue memory (`AqMemory`: two rings,
the send buffer, the receive buffers) and touches nothing; `init_hmc`
takes the backing pages once `hmc_layout()` says how many bytes. Both
come back from `into_buffers` (`take_hmc` after `shutdown`). Queues give
back their memory with `into_buffers` and move between contexts as their
buffer plus `QueueState`; the Admin Queue reports its indices as
`AqState`.

`Config::for_pci(PciKey)` gives Linux's defaults (`I40E_AQ_LEN` 256 ×
`I40E_MAX_AQ_BUF_SIZE` 4096, MSI-X, one queue pair, 2 KiB Rx buffers,
`I40E_ITR_20K`); quirks are the MAC's row (`max_ring`, the API minor it
was written for); `hw->caps` is a run-time finding (`Detected::caps`)
computed once from the firmware's API version, never mutated.

### Sharing with ice (and what would lift)

Nothing is shared with `intel-eth` today: its descriptors are the
e1000-lineage advanced format, its protocols (`MDIC`, `EERD`, `SWSM`)
are absent on i40e. The wave-8 rule keeps each AdminQ in its crate; what
a cohesion pass would lift into a new Intel family crate (Linux already
did, as `libie`):

* `wire::aq` whole: `Desc`, `Flags`, `AqRc`, `opc` for the shared opcodes
  — byte-identical to `struct libie_aq_desc`, used by i40e, ice and iavf;
* `adminq::AdminQueue` minus the register offsets: ice's control queues
  have the same head/tail/len/base registers at other offsets with the
  same field layout, so the type would take a register-set value (ice
  also has mailbox and sideband queues of the same shape);
* `wire::cmd`'s `CapElem`/`FuncCaps` record format (`libie_aqc_list_caps_elem`),
  `request_resource`/`release_resource`, `get_version` layout differs
  (i40e's `__le16` fields vs libie's bytes) and stays per driver;
* `wire::hmc::{set_bits, get_bits, CtxField}`: ice packs its queue
  contexts the same way (`ice_set_ctx()` with `struct ice_ctx_ele`);
* `wire::tx`: the 16-byte base Tx descriptor is the same on ice and iavf.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::hmc` | T3 | Kani `set_bits_writes_exactly_the_field` (every lsb < 64, width 1..=64, value: the field reads back cut to width, every other bit unchanged), `context_tables_are_disjoint`, `rx_context_ring_fields_round_trip`; proptests: `set_bits` equals Linux's typed load/mask/store per field, Tx/Rx contexts round-trip, a Linux-shaped Tx context lands at the bit positions `i40e_configure_tx_ring()` implies |
| `hmc` layout | T3 | Kani `hmc_objects_fit_and_never_overlap` (every Tx/Rx count up to `LANQMAX`; 512-byte alignment), `sd_entries_carry_their_fields`; proptest of the same; unit tests against `i40e_init_lan_hmc()`'s numbers |
| `wire::aq` | T3 | Kani `aq_descriptors_round_trip` (every 32 bytes), `aq_return_codes_strip_the_high_byte`, `aq_buffer_addresses_round_trip`; proptests |
| `wire::cmd` | T3 | Kani `queue_map_order_is_the_ceiling_log`, `nvm_chunks_stay_in_one_sector`, `link_speeds_round_trip`; proptests (VSI properties round trip, chunking, speeds); unit tests (capability parsing with NPAR, switch elements, link status, `nvm_read` bounds) |
| `wire::tx`, `wire::rx`, `tx::split_segment` | T3 | Kani `tx_data_descriptors_round_trip`, `tx_context_descriptors_round_trip`, `rx_writebacks_round_trip` (and read-format never `DD`), `tx_split_covers_the_segment` (every address, lengths to 64 KiB); proptests |
| `irq` | T3 | Kani `icr0_decision_only_masks`, `queue_causes_encode_their_list`; proptest; unit tests against Linux's values |
| `nvm` | T3 | Kani `checksum_skips_its_word`; proptest of image checksums; scenario tests through SRCTL (XL710) and the AQ (X722) |
| `AdminQueue` | T1/T2 | unit tests (geometry, register programming, completion on head, reclaim and zeroing, abandoned commands filling the ring, all-ones head is `Gone`, events re-posted); scenario tests below |
| `TxQueue`, `RxQueue` | T1/T2 | unit tests; property test: frames of 60..6000 bytes round-trip through the model byte for byte |
| `Controller` | T2 | `tests/bringup.rs` (12): XL710 probe (firmware version, caps, NVM words, capabilities, SEIDs, VSI queue map and VLAN mode as firmware holds them, switch flags, status events, HMC registers), X722 NVM through the AQ, checksum through SRCTL, contexts as the model read them at enable, link loss and return through ARQ events, down/up, shutdown and rebuild, four queue pairs on MSI-X vectors, a global reset waited out, recovery mode, blank NVM, newer API, steps out of order; `tests/datapath.rs` (7): a frame each way, a 5000-byte frame in pieces, address filter, TSO/checksum/VLAN fields, ring full and drain, the legacy `QUEUE_0` cause, the round-trip property |
| `wire::filter` | T3 | Kani `macvlan_add_elements_round_trip` (every address and VLAN: the element names its filter, starts unanswered, survives the wire; every 16 bytes re-encode but the reserved ones), `macvlan_remove_elements_round_trip`, `macvlan_descriptors_carry_count_and_seid` (every batch a 4 KiB buffer allows), `promisc_commands_change_only_their_valid_bits`; proptests of the same; unit tests against Linux's flag values and layouts |
| `wire::rss` | T3 | Kani `rss_lut_entries_stay_in_the_spread`, `rss_size_is_bounded`, `ctl0_table_size_touches_one_bit`; proptests (the default table equals `eth::rss::indir_default`, sizing bounds, little-endian dwords, Rx-control round trip); unit tests (descriptor layouts, `I40E_DEFAULT_RSS_HASHCFG(_EXPANDED)` values, `i40e_sw_init()` sizes) |
| Filters and promiscuous modes | T2 | `tests/filters.rs` (11): the NVM default removed at switch setup (two forms, the `ENOENT` an ignored result), the default address and broadcast filters, VLAN filters taking only their VLAN, removal with an absent entry (`ENOENT` tolerated, the element's error code), a filter dropped before sync never sent, a full table forcing overflow promiscuous mode and leaving it below the threshold, a 300-filter list in two batches each way, allmulti and promiscuous gating delivery (commands sent only on change), the default VSI, a refused broadcast forcing overflow, filters before the switch refused and a departed device `Gone` |
| RSS | T2 | `tests/rss.rs` (10): XL710 through registers and Rx-control commands (key, 512-entry table, hash enables), X722 through `set_rss_key`/`set_rss_lut` (expanded enables, registers direct), API 1.4 without Rx-control commands, `EAGAIN` retried then the register, each MAC's firmware refusing the other's commands, frames steered over four queues by the Toeplitz hash and the table on both MACs (the descriptor's hash checked), a caller key and table, bad tables refused, an RSS failure not stopping bring-up |
| Faults | T2 | `tests/faults.rs` (10): firmware never answering (`get_version` retried, then `Timeout { AdminReady }`), slow firmware retried into service, `ATQCRIT`, a firmware error code, `ENOMEM` capability retry, a busy NVM waited for (and timed out), no main VSI, a stuck PF reset, a queue that never enables, the device vanishing |
| Ordering and surprise removal | T2 | `tests/audit.rs`: `probe::audit::fences` and `audit::sync` over bring-up (now with the filter sync), a frame each way, the checksum, a filter add and remove with promiscuous and allmulti on and off, a service run, `down` and `shutdown`, for XL710 and X722, against `I40E`: both empty. `probe::Faulty` + `Removal::after(k)` at every access of reset → Admin Queue → capabilities → address → HMC → switch (default filter removed, RSS) → filter sync → rings → up → service to link: XL710 1133 accesses, X722 983; every run ends `Gone` or `Ok` with no lost read, none panics or hangs |
| `Send` | — | `tests/send.rs`: every control future `Send` over `NopHal`/`ZeroMmio`/`HostDma` |
| Whole stack | T2+ | `i40e_wasm_demo` (`wasm32-wasip1`, wasmtime): probe, HMC, switch, link through an AQ event, a frame each way, the partner pulled |

Counts: 70 unit tests, 56 integration tests (`audit` 4, `bringup` 12,
`datapath` 7, `faults` 10, `filters` 11, `rss` 10, `send` 2), 2 model unit
tests; 25 Kani harnesses (`scripts/kani.sh -p i40e`, all verified). Miri:
`MIRIFLAGS=-Zmiri-disable-isolation miri test -p pure-i40e --lib` was clean
before wave 10 (55 unit tests, about 23 minutes; isolation off only for
proptest's `getcwd`); not re-run for the filter and RSS codecs.

The removal sweep found one place where a departed device ended `Ok`
(fixed, regression in `audit.rs`): the posted-write flush read
(`i40e_flush()`, a `GLGEN_STAT` read whose value Linux discards) is now
checked for all ones. No fence or sync finding.

## Control-future sizes

From `tests/send.rs` (`size_of_val`, x86-64, `NopHal` + `ZeroMmio` +
`HostDma`): `reset` 1008 B, `init_adminq` 816 B, `discover` 456 B,
`setup_switch` 1248 B, `up` 952 B, `down` 872 B, `service` 496 B,
`validate_nvm_checksum` 728 B, `admin` 328 B, `sync_filters` 648 B,
`configure_rss` 808 B, `set_rss` 696 B.

## Performance

The data path is allocation-free and branch-light: a transmit writes one
16-byte descriptor per ≤16 KiB chunk, fences once and stores the tail; a
reclaim is one 32-bit load of the head write-back word; a receive is one
64-bit load of `status_error_len`, a fence and a 16-byte read. `benches/
datapath.rs` (criterion, `NopHal` + `ArrayMmio` + `HostDma`) covers
transmit+reclaim, receive+repost and the context codecs; it compiles in
every gate and has not been run for numbers.

## Integrating

See the "Wiring it into a kernel" block in `lib.rs`. A kernel provides
BAR0 as `Mmio` (`M: Clone` for queue and IRQ handles), DMA memory as
`DmaBuffer` (the Admin Queue's four regions, the HMC backing pages, ring
memory), `Sleep + Diag + Barrier` for the control path. The service task
wants running when `on_irq` says so and at the deadline `service`
returns; the misc vector is re-armed with `IrqHandle::rearm`, queue
vectors with `rearm_vector`.

## Known gaps

* **Filter-list policy is the caller's**: Linux's
  `i40e_correct_mac_vlan_filters()` (turning any-VLAN filters into VLAN 0
  ones while VLAN filters exist, and back) and `i40e_vsi_add_vlan()`'s
  copy of every address per VLAN edit its hash table; here the caller
  owns the list and decides its entries. The unicast/multicast
  promiscuous-on-VLAN commands (`uc/mc_promisc_on_vlan`, used for VFs)
  are not built.
* **Default-VSI promiscuous**: `set_promiscuous` takes Linux's main-VEB
  branch, but this driver never creates a VEB (one exists only after
  `i40e_veb_setup()`, VMDq or SR-IOV), so on a probe-time switch it uses
  unicast + multicast promiscuous; the model honours `SET_VSI_DEFAULT`
  sent directly.
* **RSS**: the main VSI's PF table only (no VMDq/VF VSI tables, no
  `get_rss_key`/`get_rss_lut`, no ethtool hash-field changes to
  `PFQF_HENA` beyond Linux's defaults); the model hashes IPv4
  TCP/UDP/other frames only.
* **TC bandwidth** (`i40e_vsi_configure_bw_alloc()`), DCB/LLDP, flow
  director, VFs/SR-IOV and the VF mailbox (`send_msg_to_pf` events are
  counted, not handled), iWARP, PTP, `set_phy_config`/flow-control,
  `get_phy_abilities`, `restart_an` (firmware before 4.33), the X722
  `GLQF_FDEVICTENA` check, the partition/port count
  (`i40e_aq_debug_read_register()` loop) and WoL.
* **HMC paged model** (`PAGED_ONLY`, `DIRECT_PREFERRED`'s fallback):
  Linux's probe uses `DIRECT_ONLY`, as here.
* **NVM writes and the NVM-update state machine** (`i40e_nvmupd_*`).
* **Rx packet types**: the checksum verdict uses the descriptor's status
  and error bits only, not the `libie` packet-type table, so a verdict is
  given for any `L3L4P` frame; tunnel offloads are not encoded.
* **Rev 0 silicon**: the probe-time CORER for PXE mode is not done (rev 0
  "was never productized").
* **QEMU**: QEMU has no i40e device; the model is the only target.
