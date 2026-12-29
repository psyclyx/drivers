# halos-igc

A pure, verified, `no_std` driver for Intel's I225 and I226 2.5 GbE
controllers (and the I220-V/I221-V parts on the same silicon). It is the
hardware knowledge of Linux `drivers/net/ethernet/intel/igc/` (register map,
advanced descriptors, the reset and initialisation order, the internal GPY
PHY with its MMD window and 2.5G advertisement, the flash-backed NVM, the
hardware semaphores and their I225 quirk, flow control, EEE and LTR, the
MSI-X layout, moderation, RSS, the I225 link debounce, the I226 and I225-V
errata, every timeout, the PCI id table) as state machines over plain data,
with every effect behind a trait the caller implements. No allocation, no
locks, no atomics, no `unsafe`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the I225 model under `wasmtime`
(`drivers/net/igc/model/examples/igc_wasm_demo.rs`).

**Model-only.** QEMU has no igc device, so there is no `boot-qemu` scenario:
`halos-igc-model` (written from the I225 datasheet's register descriptions and
what Linux expects of the silicon) is the only device this driver has run
against. Real hardware has not been tried.

## Scope

| Implemented | Where |
|-------------|-------|
| Register map with Linux names (the general block, `ICR` at `0x1500`, `EERD`/`EEWR` at `0x12014`/`0x12018`, the four queues at `0xC000`/`0xE000 + 0x40n`, `RETA`/`RSSRK` at `0x5C00`/`0x5C80`, EEE/LTR, PTM, the TSN registers `igc_reset()` touches, statistics) as `Reg` consts and `bitfield!` types | `regs.rs` |
| Advanced Tx data and context descriptors (checksum and TSO contexts, `PAYLEN`, `POPTS`, the launch-time dword and Qbv "first" bit, the four timestamp registers and timer 1), advanced Rx read and write-back descriptors, the inline Rx timestamp header (`struct igc_inline_rx_tstamps`), `igc_rx_checksum()`'s verdict, RSS types, the per-speed Rx latency | `wire/` |
| Tx ring: `igc_xmit_frame_ring()`/`igc_tx_map()` as a descriptor fill over `(BusAddr, len)` segments in 32 KiB chunks, the context descriptor for checksum/TSO/VLAN, the five-descriptor reserve (`count + 5`), the 17-byte minimum, `EOP|RS` on the last, handle-based in-order reclaim, `TX_WAKE_THRESHOLD`, the watchdog's "Tx work stuck without link" test | `tx.rs` |
| Rx ring: refill, `RDT`, the `igc_clean_rx_irq()` body with Linux's completion test (non-zero `length`, not `DD`), multi-buffer frames, `RXE` drop vs `NETIF_F_RXALL`, VLAN, checksum, RSS hash, `TSIP` frames (data offset 16) | `rx.rs` |
| Interrupts: `ICR` decode, the row-major `IVAR`, `IVAR_MISC`, `EIMS` masks, `igc_update_itr()`/`igc_set_itr()`/`igc_update_ring_itr()` (fixed 4000/s only at 10/100: 2.5G is moderated) and `igc_write_itr()` as pure functions | `irq.rs` |
| RSS: key words, default indirection table, `RETA`, `MRQC`, `RXCSUM.PCSD|CRCOFL` | `rss.rs` |
| MAC: `RAR` with flushes (`igc_rar_set()`), MAC filters with source match and queue steering (`igc_set_mac_filter_hw()`, `igc_add/del_mac_filter()`), the MTA hash, flow-control thresholds for `IGC_PBA_34K`, watermarks, pause resolution, `igc_force_mac_fc()`, `STATUS` speed with the 2.5G bit, PCIe master disable (800 x 2 ms), auto-read, collision distance, `igc_clear_hw_cntrs_base()`, manageability pass-through | `mac.rs` |
| PHY: `MDIC` at address 0 with `READY`/`ERROR` under the `PHY0` semaphore per transaction, the Clause-45 `MMDAC`/`MMDAAD` window (five transactions, as Linux), identification, `igc_phy_hw_reset()` with the `PHPM.RST_COMP` handshake and the firmware reset block, the 10/100/1000/2500 advertisement (7.32), autoneg restart, forced 10/100, link polling, power up/down, gPHY firmware version | `phy.rs` |
| NVM through the flash interface: geometry and flash detection from `EECD`, shadow-RAM reads in 512-word bursts under `EEP_SM` (plain `EERD` without flash), writes through `EEWR`, `0xBABA` validation under one hold, `igc_update_nvm_checksum_i225()` with the `FLUPD`/`FLUDONE` commit, MAC address from `RAR[0]` | `nvm.rs` |
| Semaphores: `SWSM.SMBI`/`SWESMBI` with the I225's one-shot "clear a stale `SMBI`" (`SmbiPolicy::ClearOnce`), `SW_FW_SYNC` within 200 x 5 ms, the release that reports rather than hang | `intel_eth::sem` (`ctx::Semaphore`) |
| EEE: `igc_set_eee_i225()`'s `IPCNFG`/`EEER`, `igc_ethtool_get_eee()`'s status with the half-duplex correction; LTR: `igc_set_ltr_i225()`'s thresholds from `RXPBS`, speed and the EEE wake time, written only on change | `eee.rs` |
| Statistics: `igc_update_stats()`'s register half as a read table in Linux's order (`GORCL` then `GORCH`, `TORH` alone, `RERC` into `colc`), accumulated into `intel_eth::stats::HwStats` (whose `net()` derives the interface counters); per-queue `RQDPC` read-and-clear; an update the device leaves during is discarded (`Error::Gone`) | `stats.rs` |
| Control path: `Controller::new` (reads only), `init_pci` (I226 ASPM L1.2 off, through `hw::pci::find_ext_capability`), `identify` (`igc_probe()`'s hardware half: PHY reset and id, `reset_hw`, NVM checksum, MAC address with a platform override, `RXPBS`/`TXPBS`, `igc_reset()`, `DRV_LOAD`, EEE off), `reset` (`igc_reset()` incl. PHY power-down when not running and `igc_tsn_disable_offload()`'s idle TSN state), `configure` (`igc_configure()`: rx mode, VLAN mode, `TCTL`, RSS, `RCTL`, default filter, rings, `igc_rx_fifo_flush_base()` with its IPv6-options erratum), `up`/`down`, `on_irq`, `update_itr`, `watchdog` (the link half of `igc_watchdog_task()` with the I225 one-second `IGC_FLAG_NEED_LINK_UPDATE` debounce, EEE off at half duplex, the 1000 Mb/s remote-receiver wait as a pending link-up re-checked each run, LTR via `igc_check_for_copper_link()`, statistics; returns `Watchdog { event, next }`, the deadline of its next run); `IrqHandle` (`take_irq`: `ICR` read and acknowledged with no `hal`; `rearm_queue`/`rearm_other`), `power_up_link`/`power_down_link`, EEE, filters, NVM/PHY access, `Timeouts::LINUX` | `ctrl.rs`, `ctx.rs` |
| `igc_pci_tbl` (16 ids), the I225/I226 families, `IGC_FLAG_*` bit for bit plus the per-id errata as named flags (`DISABLE_ASPM_L1_2` on I226, `NO_PTM_CROSSTSTAMP` on I225-V, `BLANK_NVM`) | `quirks.rs` |

### Linux files covered

* `igc_main.c`: `igc_reset`, `igc_power_up_link`, `igc_get/release_hw_control`,
  `igc_disable_tx_ring_hw`, `igc_configure_rx_ring`, `igc_configure_tx_ring`,
  `igc_setup_mrqc`, `igc_setup_rctl`, `igc_setup_tctl`,
  `igc_set_mac_filter_hw`, `igc_clear_mac_filter_hw`,
  `igc_set_default_mac_filter`, `igc_set_mac`, `igc_write_mc_addr_list`,
  `igc_tx_ctxtdesc`, `igc_tx_csum`, `igc_maybe_stop_tx`, `igc_tx_cmd_type`,
  `igc_tx_olinfo_status`, `igc_tx_map`, `igc_tso`, `igc_xmit_frame(_ring)`
  (without launch time), `igc_rx_checksum`, `igc_rx_hash`, `igc_rx_vlan`,
  `igc_vlan_mode`, `igc_is_non_eop`, `igc_cleanup_headers`,
  `igc_alloc_rx_buffers`, `igc_clean_rx_irq`, `igc_clean_tx_irq` (reclaim),
  `igc_find/add/del_mac_filter`, `igc_set_rx_mode`, `igc_configure`,
  `igc_write_ivar`, `igc_assign_vector`, `igc_configure_msix`,
  `igc_irq_enable/disable`, `igc_update_itr`, `igc_set_itr`,
  `igc_update_ring_itr`, `igc_ring_irq_enable`, `igc_sw_init` (defaults),
  `igc_up`, `igc_update_stats`, `igc_down`, `igc_msix_other`, `igc_write_itr`,
  `igc_has_link`, `igc_watchdog_task`, `igc_intr_msi`, `igc_intr`, `igc_rd32`
  (all-ones detection), `igc_probe` (hardware half), `igc_pci_tbl`.
* `igc_base.c` (all but the LED and `igc_get_invariants` plumbing),
  `igc_mac.c`, `igc_nvm.c`, `igc_phy.c`, `igc_i225.c` (all),
  `igc_tsn.c` (`igc_tsn_disable_offload`, `_tx_arb`, `_set_rxpbsize`,
  `_restore_retx_default`), `igc_ptp.c` (`igc_ptp_rx_pktstamp`'s header
  layout and latencies, `igc_is_crosststamp_supported`'s I225-V erratum),
  `igc_ethtool.c` (`igc_write_rss_key`, `igc_write_rss_indir_tbl`,
  `igc_ethtool_get/set_eee`), `igc_regs.h`, `igc_defines.h`, `igc_base.h`,
  `igc_hw.h`, `igc.h`.

## Layout and ownership

```text
src/lib.rs      crate docs: layers, ownership, concurrency, waiting, Lifecycle, kernel wiring
src/regs.rs     register map
src/wire/       tx.rs rx.rs: descriptor and inline-timestamp codecs (pure, usable alone)
src/tx.rs       TxQueue (a hw::DescRing): fill, doorbell, reclaim (sync, #[inline])
src/rx.rs       RxQueue (a hw::DescRing): refill, doorbell, receive (sync, #[inline])
src/irq.rs      causes, IVAR placement, EIMS, ITR as pure functions
src/rss.rs      RSS encoders
src/mac.rs      Mac: filters, flow control, speed/duplex, reset helpers, counters
src/phy.rs      Phy: MDIC, MMD window, id, reset, autoneg, forced speed, power
src/nvm.rs      Nvm: the flash interface
src/eee.rs      EEE and LTR
src/stats.rs    UPDATE: igc_update_stats()'s read table (HwStats/NetStats are intel_eth::stats')
src/ctrl.rs     Controller, Config, Timeouts::LINUX, State, Watchdog, LinkEvent, RxMode, IrqHandle
src/ctx.rs      Hw (the borrowed hal/registers/bounds a component takes), Semaphore
src/quirks.rs   igc_pci_tbl, Family, Quirks
src/error.rs    hw::errors! vocabulary: Wait, Invalid, Unsupported, Fault (+ From intel_eth's)
src/proofs.rs   Kani harnesses (cfg(kani))
tests/          scenario tests against halos-igc-model; property tests
benches/        criterion data path against hw::NopHal + ArrayMmio + HostDma
```

Ownership follows the hardware's units of exclusive access, as in
`halos-igb`: one `Controller<M: Mmio>` (registers plus the `Mac`, `Phy`, `Nvm`,
`Semaphore` components, link, interrupt, EEE and statistics state), one
`TxQueue<M, D>` per transmit queue and one `RxQueue<M, D>` per receive queue
(each touching only its own tail register; `into_buffer` hands the
descriptor memory back), one `IrqHandle<M>` per interrupt context (`ICR`
and the `EIMS`/`IMS` re-arm only), all frame buffers the caller's. Each
method asks for the narrowest effect: the data path `B: Barrier`, the
control path `H: Sleep + Diag`, the IRQ handle nothing. The driver issues
every `Fence`.

`Controller::new` reads `STATUS` and `EECD` and writes nothing. `identify`
does the register work `igc_probe()` does, in its order; `reset` is
`igc_reset()` for recovery and close.

### Sharing with halos-igb and halos-e1000e

The I225 is an igb descendant. What the Intel family shares is in
`halos-intel-eth` (role `family`, docs/cohesion-pass-4.md D1/C4) and what
IEEE 802.3 defines is in `halos-eth` (role `spec`); this crate keeps only
what the I225 does differently:

| Shared, from | Here |
|--------------|------|
| `intel_eth::desc` (advanced Tx/Rx descriptors) | `wire/`: completion by `length` not `DD`, `RXE`-only drops, `SMD` types, the inline timestamp, the verdict without the 82576 SCTP erratum |
| `intel_eth::mdic`, `nvm::Eerd`, `sem::Semaphore` | `phy.rs` (MMD window, `settle_first` for "Poll the ready bit"), `nvm.rs` (flash bursts, `FLUPD` commit), `ctx::Semaphore` with `SmbiPolicy::ClearOnce` and no `EECD` grant |
| `intel_eth::itr` | `irq.rs`: the fixed 4000/s only at 10/100 (igb: everything but 1000) |
| `intel_eth::rss` | `rss.rs`: `RetaLayout::LOW2` (four queues), `RXCSUM` |
| `intel_eth::filters`, `fc::FlowControl`, `stats` | `mac.rs`: the I225 filters with source match and queue steering (`Rah::QSEL`), `IGC_PBA_34K` thresholds; `regs::stats`: `RERC`, `HTDPMC`, `TLPIC`/`RLPIC` |
| `eth::{MacAddr, link::{Speed, Duplex}, pause::{FcMode, resolve}, mii, mmd, rss::MS_KEY}` | the PHY register names (`phy::reg` values are `eth::mii`/`eth::mmd`'s), the default RSS key |

The shared protocols report in this crate's error vocabulary: `error.rs`
has a same-named variant for each `intel_eth::{Wait, Invalid, Fault}` and
three `From` impls, so an `MDIC` timeout is `Error::Timeout { waiting_for:
Wait::MdicReady, .. }` and its `Event::Waited` says `igc: wait MdicReady`.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire/` codecs | T3 | Kani: data and context descriptors round-trip for every field value and classify (`tx_data_roundtrip`, `tx_context_roundtrip`), TSO lengths partition the header (`tso_context_lengths`), write-backs round-trip (`rx_writeback_roundtrip`), a posted descriptor has zero length and status (`rx_read_desc_not_written_back`), RSS types (`rss_type_roundtrip`), `igc_rx_checksum()`'s order and the `RXE`-only frame error (`rx_checksum_verdict_rules`), the timestamp header (`rx_timestamps_roundtrip`); proptest round-trips |
| `mac` | T3 | Kani: `RAR` words round-trip with `AV` iff non-zero (`rar_roundtrip`), MAC filter `AV`/`ASEL`/`QSEL` (`mac_filter_words_rules`), multicast hash equals Linux's formula and its `MTA` slot is in range (`mc_hash_in_table`), pause resolution bounds (`resolve_fc_bounds`), `CTRL.TFCE/RFCE` mirror the mode (`fc_ctrl_matches_mode`), thresholds ordered and aligned (`fc_thresholds_ordered`), watermarks only with Tx pause (`fc_watermark_regs_only_with_tx_pause`), 2.5G speed decode (`speed_duplex_decode`); proptests: the Annex 28B table, Linux's hash with its shift search |
| `nvm` | T3 | Kani: word size a power of two in 64..=32768 (`nvm_word_size`), `EERD`/`EEWR` encodings (`eerd_eewr_encodings`), `is_valid_ether_addr` (`valid_ether_addr`); proptest: `checksum_word` completes any image to `0xBABA` |
| `phy` | T3 | Kani: the advertisement never offers 1000/2500 half, sets exactly the requested speeds and pause bits and keeps foreign bits (`autoneg_regs_rules`); forced speed/duplex (`forced_phy_ctrl_consistent`); proptest of the same against a transcription |
| `irq` | T3 | Kani: the eight `IVAR` slots of four queues disjoint (`ivar_entries_are_disjoint`), byte/`IVAR_MISC`/`EIMS` round-trip (`ivar_byte_roundtrip`), ITR rules and ranges incl. the 10/100 fixed rate (`update_itr_rules`, `set_itr_range`, `update_ring_itr_range`), `EITR` encoding (`eitr_encoding`) |
| `rss`, `rx::bsizepkt`, `tx::data_descriptors_needed`, queue registers | T3 | Kani: `MRQC`/`RXCSUM` (`mrqc_and_rxcsum`), `BSIZEPKT` exact (`bsizepkt_exact`), descriptor count covers every byte (`descriptors_cover_segments`), queue register layout (`queue_register_layout`); proptest: `RETA` round-trip |
| `eee`, `quirks` | T3 | Kani: `IPCNFG`/`EEER` per mode with foreign bits kept (`eee_regs_rules`), LTR values fit the 10-bit field for every speed, wake time and buffer up to 40 KiB (`ltr_values_fit`; Linux programs 34), every id's flags agree with its family and the errata sit where Linux has them (`board_flags_follow_family`); proptest: LTR against a 64-bit transcription of `igc_set_ltr_i225()` over every buffer size |
| `stats` | T1 | Unit test of the read order (`UPDATE`); proptest: accumulation is additive; the accumulator and its table form are `intel_eth::stats`'s (unit test and doctest there) |
| `TxQueue`, `RxQueue` | T1/T2 | Proptests: Tx ring against a FIFO of handles (accounting, the five-descriptor reserve, in-order reclaim, `TDT`), `igc_tx_map()`'s shape (every byte in order in ≤ 32 KiB chunks, `PAYLEN` only first, `EOP|RS` only last), Rx slots in order only once written back; scenario tests: single/scatter-gather/TSO transmit, VLAN insertion, UDP checksum offload verified end to end, timestamp requests, receive with checksum/VLAN strip/RSS hash (the Microsoft vectors), RSS steering over four queues by `RETA`, 5000-byte multi-buffer frames at MTU 9000, inline timestamps, filters (unicast/broadcast/MTA/promiscuous), `RXE` vs `rx_all`, ring full/order/wrap, Rx starvation and `RQDPC`, loopback, counters, moderation |
| `Controller` | T2 | Scenario tests: attach writes nothing, config space (I226 L1.2 cleared, I225 untouched, I225-V PTM flag), probe order (`GIO_MASTER_DISABLE` < `RCTL=0` < `CTRL.RST` < `RXPBS` < `VET`), `DRV_LOAD`, EEE off at probe, PHY powered down when not running, TSN idle defaults, MAC sources (platform override, blank NVM refused), 2.5G link with full flow control, partner-limited 1000 with Rx-only pause, 100-only advertisement, half duplex without pause, forced 100F/10H, link down/up, the one-second debounce, MSI-X layout and vector 1 on Tx, legacy `IAM` and shared-line "not ours", EEE negotiation and `LTRC`/`LTRMAXV` with the wake time, EEE off at half duplex, ring/`SRRCTL`/thresholds/`RCTL`/`TCTL`/`RLPML`/`MRQC`/`RFCTL` programming, filters and steering, down/reset/restart, NVM write + checksum + flash commit, Rx FIFO flush with manageability, PHY and MMD access, power, I226 `RETX_CTL` |
| Fault handling | T2 | `MDIC` never ready (96 ms, semaphores released, next probe works), `MDIC` error, bad checksum, `EERD` never done (500 ms), flashless parts (no validation, writes refused), flash update and `EEWR` timeouts, `AUTO_RD` and master disable (1.6 s) logged not fatal, firmware holding `SW_FW_SYNC` (1 s), stuck `SWSM` vs a stale `SMBI` cleared once, `RST_COMP` never set (logged), PHY reset blocked by firmware (no reset, no link setup, no power down), link never up (no LTR), Tx hang and recovery, lost link with queued Tx, `DRSTA`, the device vanishing at attach/reset/watchdog, slow `MDIC`/`EERD`, error display |
| Ordering and surprise removal | T2 | `tests/audit.rs`: `probe::audit::fences` and `audit::sync` over bring-up to a live link, a frame each way (completion reclaimed, buffer re-posted), statistics and `down`, against the `IGC` map: both empty. A `probe::Faulty` `GoneAfter { accesses: k }` sweep over every k of attach → identify → power-up → configure → up → watchdog to link (about 2,600 accesses): every run returns an error of kind `Gone` or, past the last access, a correct bring-up; none panics, hangs or reports a link or MAC from all-ones reads |
| Whole stack | T2+ | `igc_wasm_demo` under `wasmtime`: probe, 2.5G link, Tx, Rx with RSS hash, the debounce, a Tx hang and recovery, counters |

Counts: 26 unit tests, 52 scenario tests (`bringup` 18, `datapath` 13,
`faults` 18, `audit` 3), 8 property tests, 5 model unit tests; 34 Kani harnesses
(`scripts/kani.sh -p igc`, all verified). Cohesion pass 4 moved the
shared encoders to `intel-eth`/`eth`; their unit tests went with them
(eight here duplicated tests the family crate carries), while the Kani
harnesses stay here, instantiated with igc's parameters (128 `MTA` words,
`RetaLayout::LOW2`, igc's fixed-rate speeds, the `timer1`/`idx` alias), so
the count is unchanged. The audit (pass 4, P4-e) found and fixed: the
ring zeroing in `configure_tx_ring`/`configure_rx_ring` (and at queue
construction) reached `TXDCTL`/`SRRCTL` with no `DmaWrite` fence (both
now take `hal` and fence; the constructors no longer zero); an
all-ones MAC address after removal reported as an invalid address, not
`Gone`; a watchdog run that lost the device mid-way reporting a link from
all-ones `STATUS`/PHY reads and adding all-ones counters to the totals.
the count is unchanged. The fault tests assert the timed-out wait's label
and bound (`Error::Timeout { waiting_for, timeout }`) and, where Linux only
logs, the `Event::Ignored` the driver emits (`sim.events()`).

Control futures are `Send` whenever the register block is `Sync`
(`ctrl::tests::control_futures_are_send`; `ArrayMmio` is `Cell`-backed, so
the test uses `hw::testing::ZeroMmio`). Their sizes (x86_64, debug):
`identify` 1376 B, `reset` 1272 B, `watchdog` 1144 B, `power_up_link`
1160 B. Miri: the unit
tests pass under `MIRIFLAGS=-Zmiri-disable-isolation` (proptest's failure
persistence needs `getcwd`). `wasm32-unknown-unknown` and
`x86_64-unknown-none` builds check the `no_std`, no-`unsafe`,
no-allocation claim.

## Performance

`cargo bench -p halos-igc` (criterion, `NopHal`,
x86_64, one 1514-byte frame per iteration, release profile; a loaded
32-thread host, so upper bounds; measured before cohesion pass 4 and not
re-run since). igb's numbers from its README for the same
benchmark:

| Benchmark | What it measures | igc | igb |
|-----------|------------------|-----|-----|
| `tx_enqueue_kick` | one data descriptor, `EOP|RS` patch, fence, `TDT` store | 14.5 ns | 14.7 ns |
| `tx_enqueue_kick_csum` | the same with a checksum context descriptor | 18.7 ns | 17.6 ns |
| `tx_transmit_reclaim` | transmit, fake `DD`, reclaim | 10.7 ns | 11.0 ns |
| `tx_reclaim_pending` | reclaim of an unfinished handle: one 32-bit load | 1.29 ns | 1.07 ns |
| `rx_receive_repost` | write-back decode (checksum, RSS, VLAN), re-post, `RDT` store | 9.2 ns | 9.0 ns |
| `rx_poll_empty` | `receive` with nothing pending: one 16-bit load of `length` | 2.5 ns | 2.7 ns |

`benches/datapath.rs::probe_transmit` and `probe_receive` are the
`#[inline(never)]` entries for `cargo asm`.

## Integrating

```text
let cfg = Config::for_pci(PciKey::read_from(&pci)).ok_or(..)?; // int_mode = Legacy to poll
let mut ctrl = Controller::new(bar0, cfg)?;              // reads only
ctrl.init_pci(&pci);                                     // I226: ASPM L1.2 off on this function
let irq = ctrl.irq_handle();                             // to the interrupt context
let mac = ctrl.identify(hal, platform_mac).await?;       // igc_probe()'s hardware half
let tx = TxQueue::new(dma, ctrl.mmio_handle(), 0, 256)?; let rx = RxQueue::new(dma, ctrl.mmio_handle(), 0, 256, ctrl.rx_options())?;
ctrl.power_up_link(hal).await?; ctrl.configure(hal, &mut tx, &mut rx, RxMode { .. }).await?;
rx.refill(buffers); rx.ring_doorbell(hal); ctrl.up(hal);
at w.next and on LSC: let w = ctrl.watchdog(hal).await?; match w.event { .. }; schedule w.next
irq: let i = irq.take_irq(); (owner) ctrl.on_irq(i); poll; ctrl.update_itr(v, rx_work, tx_work); irq.rearm_queue(eims)
close: ctrl.down(hal).await; ctrl.reset(hal).await?; ctrl.disable_tx_ring_hw(0); tx.reset(); rx.reset()
remove: ctrl.release_hw_control(); let mem = (tx.into_buffer(), rx.into_buffer());
```

* `Config::for_pci` applies `igc_pci_tbl` and `igc_sw_init()`/`igc_probe()`'s
  defaults: ITR 3, 2048-byte buffers, MSI-X, advertise 0xAF (10/100/1000/2500),
  flow control resolved to full, VLAN stripping on, EEE off, one RSS queue.
  The RSS key is the Microsoft verification key rather than Linux's random
  one; set `Config::rss_key` to randomise.
* `identify` takes the platform's MAC address (`eth_platform_get_mac_address()`)
  if the caller has one; a blank-NVM part needs it.
* The watchdog never sleeps: it returns `Watchdog::next`, when it wants to
  run again (`Timeouts::watchdog` 2 s, `watchdog_debounce` 1 s while
  debouncing a link change, one 100 ms `remote_rx_status` poll while a
  1000 Mb/s link-up waits for the partner's receiver, up to 2 s, as Linux's
  `msleep` loop did inside the task), and wants to run right after an
  `LSC`. On `LinkEvent::Down` with
  `TxQueue::has_pending_work()`, do what `igc_reset_task()` does.
* `Quirks::DISABLE_ASPM_L1_2` asks the caller's PCIe core to disable L1.2 on
  the upstream port too (`init_pci` only owns this function's config space).
  `Quirks::NO_PTM_CROSSTSTAMP` marks the I225-V, where Linux refuses PTM
  cross-timestamping ("lockups when bringing the interface up/down").
* The data path never blocks; `Error::Gone` comes from `STATUS` reading
  all ones at the start of `identify`/`reset`/the watchdog, or from any
  labelled register wait reading all ones.
* Interrupt context gets an `IrqHandle` (a register handle and the
  interrupt mode): `take_irq` reads and acknowledges `ICR` and returns a
  plain `Irq`; it takes no `hal`, so it cannot log or sleep, and it runs
  while a control-path future holds the `Controller`. The owner applies
  the result with `on_irq` (an `LSC` makes the next watchdog look at the
  PHY).

## Known gaps

* **PTP**: `SYSTIM`, `TIMINCA`, Tx timestamp registers, `igc_ptp_*`, PTM
  cycles. The wire formats (timestamp request bits, the inline Rx header, the
  latencies) are here; the clock is not. `init_pci` does not enable PTM
  (`pci_enable_ptm` is the PCI core's).
* **TSN**: launch time (`igc_tx_launchtime()`, the empty-frame insertion),
  Qbv (`igc_tsn_enable_offload()`), CBS, frame preemption (FPE/mPackets),
  the `igc_tsn_adjust_txtime_offset()` link-speed offsets, the I226 retry
  buffer threshold. `reset` programs the idle TSN state Linux leaves; the
  reserve of five Tx descriptors is kept so launch time can be added.
* Ethtool n-tuple filters (`igc_nfc_*`: EType, VLAN priority, flex filters,
  default queue), header split, XDP/AF_XDP, LEDs (`igc_leds.c`),
  Wake-on-LAN, suspend/resume, runtime PM, `igc_diag.c` self tests,
  `igc_dump.c`.
* `igc_get_phy_info()` is a null op on igc; the cable-length/polarity
  diagnostics of other PHYs do not exist here either.
* Multi-queue is supported through the building blocks (`configure_rx_ring`
  per ring, `rss_queues`, `assign_vector`), but `configure`/`up` wire one
  queue pair; a caller with four queue vectors assigns vectors 2..4 itself.
* The model resolves RSS over IPv4 only (IPv6 frames get no hash), and does
  not segment TSO frames (it records them whole).
* Real I225/I226 hardware has not been tried; the model is the only device.
