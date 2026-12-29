every run ends in `Kind::Gone` or in the clean outcome having lost no reads (only trailing writes). Finding fixed (wave 6, regression `link_up_with_ctrl_reading_all_ones_is_gone`): the watchdog's link-up step decoded an all-ones `CTRL` (read for the flow-control message after the link and PHY checks) as RX/TX and reported `LinkEvent::Up` for a departed device; it is `Gone` # halos-igb

A pure, verified, `no_std` driver for Intel's igb gigabit Ethernet family
(82575, 82576, 82580, I350, I354, I210, I211). It is the hardware knowledge of
Linux `drivers/net/ethernet/intel/igb/` (register map, advanced descriptor
formats, reset and initialisation ordering, PHY and NVM access protocols and
their hardware semaphores, flow-control resolution, the three MSI-X vector
schemes, interrupt moderation, RSS, every timeout, the PCI id table) expressed
as state machines over plain data, with every effect on the world behind a
trait the caller implements. The logic igb shares with e1000e and igc
(MDIC, EERD, the semaphores, the advanced descriptors, ITR, RSS, receive
filters) lives in `halos-intel-eth`; the IEEE pieces (pause resolution,
link speed, CRC, frame codecs) in `halos-eth`. No allocation, no locks, no atomics, no `unsafe`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the 82576 model under `wasmtime`
(`drivers/net/igb/model/examples/igb_wasm_demo.rs`) and QEMU's `-device igb`
on bare-metal aarch64 (`harness/boot-qemu`, scenario `igb_arp_roundtrip`).

## Scope

| Implemented | Where |
|-------------|-------|
| Register map with Linux names (`CTRL STATUS EECD EERD CTRL_EXT MDIC MDICNFG PHPM FC* VET ICR ICS IMS IMC IAM EICR EICS EIMS EIMC EIAC EIAM GPIE IVAR IVAR_MISC MSIXBM EITR RCTL TCTL RXPBS PBA EEMNGCTL RXCSUM RLPML MRQC RETA RSSRK VMOLR DVMOLR UTA VFTA MTA RAL/RAH MANC GCR SWSM FWSM SW_FW_SYNC TSICR` and the VF mailbox), the per-queue `RDBAL..RXDCTL`/`TDBAL..TXDCTL` with the queue 0-3 / 4-15 split, statistics) as `Reg` consts and `bitfield!` types | `regs.rs` (an `hw::regs!` map, `IGB`; shared rows re-exported from `intel_eth::regs`) |
| Advanced Tx data and context descriptors, advanced Rx read and write-back descriptors, `RSS` type, packet type, `igb_rx_checksum()` verdict with the 82576 SCTP erratum | `wire` = `intel_eth::desc` |
| Tx ring: `igb_xmit_frame_ring()`/`igb_tx_map()` as a pure descriptor fill over `(BusAddr, len)` segments, the context descriptor for checksum/TSO/VLAN (`igb_tx_csum()`, `igb_tso()`), the 82575 per-ring context index, `EOP|RS` on the last descriptor, the three-slot gap of `igb_maybe_stop_tx()`, handle-based in-order reclaim, `TX_WAKE_THRESHOLD` | `tx.rs` |
| Rx ring: refill from caller `BusAddr`s, `RDT` doorbell, the `igb_clean_rx_irq()` loop body (multi-buffer frames via `EOP`, frame errors vs `NETIF_F_RXALL`, VLAN, checksum, RSS hash, timestamp flag), `SRRCTL.BSIZEPKT` encoding | `rx.rs` |
| Interrupts: `ICR` decode (`igb_intr()`, `igb_msix_other()`), the three vector schemes (82575 `MSIXBM`, 82576 column-major `IVAR`, 82580+ row-major `IVAR`), `EIMS` masks, the `EITR` encodings, [`IrqHandle`] (`take_irq`, `rearm_*`); the ITR algorithm is `intel_eth::itr` | `irq.rs` |
| SFP modules behind `I2CCMD`, pure only: the `igb_read_sfp_data_byte()` and `igb_read_phy_reg_i2c()` commands and replies, the medium `igb_set_sfp_media_type_82575()` picks from the SFF-8472 identifier and Ethernet compliance bytes (`sff`), the word span of `igb_get_module_eeprom()`; the module-info decision is `sff::module_info` (`DdmPolicy::Ignored`, as `igb_get_module_info()`) | `sfp.rs`, `regs::I2ccmd` |
| RSS: key words, the default redirection table, `RETA` encoding (82575's 7:6 field), `MRQC` (RSS, VMDq, VMDq+RSS), `RXCSUM.PCSD/CRCOFL` | `rss.rs` |
| MAC: RAR with pool bits (`igb_rar_set_index()`), MTA (`igb_hash_mc_addr()`), UTA, VFTA (with the I350 ten-write erratum), speed/duplex (I354 2.5G), collision distance, `igb_force_mac_fc()`, watermarks and the PBA arithmetic of `igb_reset()`, the IEEE pause resolution of `igb_config_fc_after_link_up()`, PCIe master disable, auto-read-done, completion timeout, LEDs (`igb_id_led_init()`), clear-on-read counters | `mac.rs` |
| PHY: `MDIC` with `READY`/`ERROR`, IGP paging (82575/82576) and direct access (82580+), the per-access `SW_FW_SYNC` PHY semaphore, `igb_get_phy_id()` and classification, reset block, `igb_phy_hw_reset()`, cfg-done (`EEMNGCTL`/`EEMNGCTL_I210`), IGP3 init script, soft reset, `igb_phy_has_link()`, autoneg advertisement with flow control, `igb_copper_link_setup_m88()`/`_m88_gen2()`/`_igp()`/`_82580()`, forced speed/duplex with the M88 DSP reset, D0 LPLU, downshift, master/slave, cable length, power up/down | `phy.rs` |
| NVM: geometry from `EECD`, `EERD` reads, I210 shadow RAM (`EEP_SM` bursts) and iNVM records, checksums per MAC (82575/82576, 82580 compat regions, I350 four ports, I210), MAC address, alternate MAC pointer (82575/82576), init-control word 0x0F flow control (per port on I350), LED defaults | `nvm.rs` |
| Semaphores: `intel_eth::sem` with igb's `SMBI` policy (fail before I210, clear-once from I210) and the 82575 `EECD` grant around NVM access | `sem.rs` |
| Control path: `Controller` (`new` only reads; `init_pci` for the PCIe completion timeout; `reset` = probe-time PHY identification + `igb_reset()` with `igb_reset_hw_82575()`/`_82580()` and `igb_init_hw_82575()`), `configure` (`igb_configure()`: `DRV_LOAD`, rx mode, `TCTL`, `MRQC`, `RCTL`, Tx and Rx rings), `setup_tctl`/`setup_mrqc`/`setup_rctl`/`configure_tx_ring`/`configure_rx_ring` for several queues, `up` (`igb_configure_msix()`, `igb_assign_vector()`, `EITR`, `igb_irq_enable()`), `down`, `irq_handle`/`on_irq`, `update_itr`, `watchdog` (the link half of `igb_watchdog_task()`, returning its next deadline; the remote-receiver wait is a deadline, not a sleep), VLAN filter, MAC address, PHY power, NVM/PHY access, `Timeouts::LINUX` | `ctrl.rs` (with `Timeouts`), `ctx.rs` |
| `igb_pci_tbl` (35 rows) to `MacType`, media and flashless flag; `IGB_FLAG_*` as a `hw::flags!` set; `BoardInfo::refine` from `CTRL_EXT.LINK_MODE`, `STATUS.FUNC`, `FWSM.MODE` | `quirks.rs` |

### Linux files covered

* `igb_main.c`: `igb_probe` (hardware half), `igb_sw_init` (defaults),
  `igb_reset`, `igb_configure`, `igb_setup_tctl`, `igb_configure_tx`,
  `igb_configure_tx_ring`, `igb_setup_rctl`, `igb_configure_rx`,
  `igb_configure_rx_ring`, `igb_setup_srrctl`, `igb_set_vmolr`,
  `igb_set_rx_mode`, `igb_vlan_mode`, `igb_vfta_set` (no VFs),
  `igb_set_default_mac_filter`, `igb_rar_set_index`, `igb_setup_mrqc`, `igb_up`,
  `igb_down` (up to the reset), `igb_configure_msix`, `igb_assign_vector`,
  `igb_write_ivar`, `igb_irq_enable/disable`, `igb_intr`, `igb_msix_other`,
  `igb_ring_irq_enable`, `igb_update_itr`, `igb_set_itr`,
  `igb_update_ring_itr`, `igb_write_itr`, `igb_watchdog_task` (link part),
  `igb_has_link`, `igb_xmit_frame_ring`, `igb_tx_map`, `igb_tso`,
  `igb_tx_csum`, `igb_tx_ctxtdesc`, `igb_maybe_stop_tx`, `igb_clean_tx_irq`,
  `igb_alloc_rx_buffers`, `igb_clean_rx_irq`, `igb_is_non_eop`,
  `igb_rx_checksum`, `igb_rx_hash`, `igb_get_hw_control`,
  `igb_release_hw_control`, `igb_power_up_link`, `igb_power_down_link`,
  `igb_pci_tbl`.
* `e1000_82575.c` (reset_hw for both generations, init_hw, copper link setup,
  check_for_link, PHY/NVM params, cfg-done, D0 LPLU, semaphores, checksum
  variants, `igb_rxpbs_adjust_82580`), `e1000_mac.c`, `e1000_phy.c`,
  `e1000_nvm.c`, `e1000_i210.c` (shadow RAM, iNVM, semaphores),
  `e1000_mbx.c` (error codes only), `igb_ethtool.c` (RSS key/table writers),
  `e1000_regs.h`, `e1000_defines.h`, `e1000_82575.h`, `e1000_hw.h`, `igb.h`.

## Layout and ownership

```text
src/lib.rs      crate docs: layers, ownership, the concurrency contract, waiting, Lifecycle, kernel wiring
src/regs.rs     register map (`Reg` consts, `bitfield!` types), queue register arithmetic
src/tx.rs       TxQueue (a hw::DescRing): descriptor fill, doorbell, handle-based reclaim (sync, #[inline])
src/rx.rs       RxQueue (a hw::DescRing): refill, doorbell, receive (sync, #[inline])
src/irq.rs      IrqHandle, interrupt causes, vector placement, EIMS masks
src/rss.rs      RSS key/table/MRQC encoders
src/mac.rs      Mac: filters, flow control, speed/duplex, reset helpers, LEDs, counters
src/phy.rs      Phy: MDIC, paging, identification, reset, autoneg, per-PHY link setup
src/nvm.rs      Nvm: EERD, I210 shadow RAM and iNVM, checksums, MAC address
src/sem.rs      the shared Semaphore with igb's policy and NVM grant
src/stats.rs    igb_update_stats()'s read tables (HwStats/NetStats are intel_eth::stats')
src/ctrl.rs     Controller, Config, Timeouts::LINUX, State (hw::staged!), LinkEvent, RxMode
src/ctx.rs      Hw: the borrowed (hal, BAR0, bounds) a register sequence runs in
src/quirks.rs   Quirks (hw::flags!), MacType, BoardInfo, PCI_ID_TABLE
src/error.rs    the hw::errors! vocabulary: Wait, Invalid, Unsupported, Fault
src/proofs.rs   Kani harnesses (cfg(kani))
tests/          scenario tests against halos-igb-model through halos-sim; property tests
benches/        criterion data-path benchmark against hw::NopHal + ArrayMmio + HostDma
```

Ownership follows the hardware's units of exclusive access:

* `Controller<M>` owns the register handle and composes `Mac`, `Phy`, `Nvm`
  and `Semaphore`. One task drives it (`&mut self` async).
* `TxQueue<M, D>` owns one transmit ring's descriptor memory and a handle
  used only for its `TDT`; `RxQueue<M, D>` likewise; `into_buffers` hands both
  back for `RDT`. Each is independently
  ownable (up to 16 of each), so a kernel can put them under different locks
  or on different CPUs.
* `IrqHandle<M>` (`Controller::irq_handle`): a register handle plus the
  interrupt mode and "other" mask fixed at attach. `take_irq` reads and
  acknowledges `ICR` with no `hal` (so it cannot log or wait) and none of the
  controller's state, so an LSC is acknowledged even while `watchdog` or
  `reset` holds the controller; the owner applies it with `on_irq`.
* Frame buffers belong to the caller: transmit takes `hw::Segment { addr, len }`
  iterators and returns a `TxHandle` the caller keeps until `reclaim`; receive
  takes `BusAddr`s to post and returns the `Slot` each frame (or piece of a
  frame) landed in. The driver never reads or writes payload.
* The driver issues every `Fence`: `DmaWrite` before each doorbell, `DmaRead`
  after seeing `DD`. The caller only implements `Barrier::fence`; the data
  path asks for nothing else (`B: Barrier`), waits for `Sleep + Diag`.

`Controller::new` reads `STATUS`, `CTRL_EXT`, `FWSM` and `EECD` and writes
nothing. The register writes Linux does at probe time
(`igb_init_phy_params_82575()`: `CTRL_EXT.I2C_ENA`, the PHY id reads) happen on
the first `reset()`, as does `igb_probe()`'s `read_mac_addr` between
`reset_hw` and `init_hw`, so `init_rx_addrs()` never clears `RAR[0]` with an
unknown address.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire` codecs (`intel_eth::desc`) | T3 | Kani in `intel-eth` (round-trips, TSO lengths, no `DD` on read descriptors, `RssType`, checksum verdict); proptest round-trips |
| `mac` pure functions | T3 | Kani: pool bits per MAC (`rah_pool_placement`), igb's advertisement resolved by `eth::pause::resolve` never grants more than asked (`resolve_fc_bounds`), watermarks ordered and aligned (`fc_thresholds_ordered`); RAR words, multicast hash, `VFTA` and `FCRTL`/`FCRTH` in `intel-eth`, 82575 PBA bounds (`pba_82575_bounds`), 82580 `RXPBS` table (`rxpbs_table_total`), speed/duplex decode (`speed_duplex_decode`); proptests against transcribed models |
| `nvm` pure functions | T3 | Kani: word size a power of two in 64..=32768 (`nvm_word_size`), per-port regions disjoint (`nvm_port_offsets_disjoint`), iNVM records round-trip (`invm_record_roundtrip`); proptest: `checksum_word` completes any image to `0xBABA` |
| `phy` pure functions | T3 | Kani: advertisement keeps foreign bits, never 1000/half, pause per mode (`autoneg_regs_rules`); forced speed/duplex consistent in `CTRL` and `BMCR` (`force_speed_duplex_consistent`); master/slave round-trip (`ms_type_roundtrip`); cable-length table ordered (`m88_cable_length_ordered`) |
| `irq` pure functions | T3 | Kani: IVAR entries in range and pairwise disjoint for both schemes (`ivar_entries_are_disjoint`), IVAR byte round-trip (`ivar_byte_roundtrip`), MSIXBM/EIMS bit layout (`msixbm_and_eims`), `EITR` encoding (`eitr_encoding`); the ITR state machine in `intel-eth`; proptests against transcriptions of `igb_update_ring_itr()`/`igb_set_itr()` |
| `sfp` | T3 | Kani: `I2CCMD` SFP command is Linux's macro arithmetic for every address and refused past `0x1FF` (`sfp_read_is_linux`), reply decode (`i2ccmd_reply_decodes`), module-EEPROM word span (`eeprom_words_cover`), media decision consistent (`sfp_media_is_consistent`); unit tests of every branch of `igb_set_sfp_media_type_82575()`; proptests of the same. Not exercised against a device: nothing calls it until SerDes/SGMII attach exists |
| `rss`, `rx::bsizepkt`, `tx::data_descriptors_needed`, queue registers | T3 | Kani: `MRQC` modes (`mrqc_modes`), `BSIZEPKT` exact (`bsizepkt_exact`), descriptor count covers every byte of a segment with none to spare, at any limit (`descriptors_cover_segments`), and adds up over a frame (`descriptors_add_up`), queue register layout (`queue_register_layout`); proptest: `RETA` round-trip per MAC |
| `TxQueue`, `RxQueue` | T1/T2 | Proptest state machines against reference FIFOs (free/in-flight accounting, the gap, in-order reclaim, tail registers; slot order on receive); scenario tests against the 82576 model: single/multi-segment transmit, chunking, VLAN insertion, UDP checksum offload verified end to end, TSO context, ring full and reclaim order, receive, verified Rx checksum, wraparound, starvation, multi-buffer frames, frame errors vs `rx_all`, VLAN strip and filter, unicast/broadcast/promiscuous filtering, MAC loopback |
| `Controller` bring-up, link, filters, interrupts | T2 | Scenario tests: attach writes nothing, SerDes/SGMII refused, reset order (`GIO_MASTER_DISABLE` < `RCTL=0` < `CTRL.RST` < `SLU` < `FCRTH` < `VET`), second reset does not re-identify, watchdog link up/down/flaps with flow-control resolution, the watchdog's returned deadline (2 s, and 100 ms steps while the partner's receiver settles, never sleeping), control futures `Send` over a `Sync` BAR, ring/`SRRCTL`/thresholds/`VMOLR`/`RLPML`/`MRQC` programming, legacy vector 0 and MSI-X layout (`GPIE`, `IVAR_MISC`, vector 1 asserted on Tx), receive filters, VLAN table, down/reset/configure/up, PHY and NVM access, PHY power, `set_mac_addr`, `init_pci`, forced speed |
| Fault handling | T2 | MDIC never ready (96 ms, `Wait::MdicReady`, semaphore released), MDIC error, unknown PHY, bad NVM checksum, `EERD` never done (500 ms), `AUTO_RD` never set and master disable stuck (logged, not fatal, as Linux), cfg-done never set, firmware holding `SW_FW_SYNC` (1 s, `Timeout(SwFwSync)`), stuck `SWSM` (`Timeout(SwsmSmbi)`), link never up, Tx hang and recovery, `DRSTA`, shared-line "not ours", device vanishing before and after bring-up, an invalid (multicast or zero) station address refused as `Fault::InvalidMacAddr`, shortened `Timeouts`, slow MDIC/EERD, error display |
| Ordering and removal (`tests/audit.rs`) | T2 | `probe::audit::fences` and `probe::audit::sync` clean over bring-up to link, a transmitted frame reclaimed and a received frame read back and reposted; a `probe::Faulty` over `probe::fault::Removal::after(k)`, each control step under `Sim::run_within`, sweep over every `k` of attach, reset, NVM checksum, MAC read, `configure` and the watchdog up to link (2,206 accesses), and a second sweep over everything after link up: a frame out and reclaimed, a frame in and reposted, `take_irq`, `update_stats`, the watchdog, `down`, `reset`, `configure`, `up` and the watchdog to link again (2,108 more): every run ends in `Kind::Gone` or, when removal comes after the last value it decides on, in the clean outcome |
| Whole stack | T2+ | `igb_wasm_demo` under `wasmtime` (probe, link, Tx, Rx, hang, recovery); `boot-qemu` on aarch64 against QEMU 11's `-device igb`: ARP for the user-net gateway and its reply |

Counts: 29 unit tests, 66 scenario tests (`bringup` 22, `datapath` 19,
`faults` 21, `audit` 4), 17 property tests, 26 Kani harnesses here (`scripts/kani.sh -p
igb`) plus the 20 in `intel-eth` that moved with the shared code (35 before
the split), 11 model unit tests. The `no_std`, no-`unsafe`, no-allocation claim is checked
by the `wasm32-unknown-unknown` and `x86_64-unknown-none` builds in
`scripts/check.sh`. Miri has not been run on this crate.

## Performance

`cargo bench -p halos-igb` (criterion, `NopHal`,
x86_64, one frame per iteration, release profile; measured on a loaded
32-thread host before cohesion pass 4, so read as upper bounds; not re-run
since):

| Benchmark | What it measures | Time |
|-----------|------------------|------|
| `tx_enqueue_kick` | one 1514-byte segment: advanced data descriptor, `EOP|RS` patch, fence, `TDT` store (includes the periodic ring reset) | 14.7 ns |
| `tx_enqueue_kick_csum` | the same with a checksum context descriptor in front | 17.6 ns |
| `tx_transmit_reclaim` | transmit, fake `DD`, reclaim (head advance) | 11.0 ns |
| `tx_reclaim_pending` | reclaim of an unfinished handle: one 32-bit load | 1.07 ns |
| `rx_receive_repost` | advanced write-back decode (checksum, RSS, VLAN), re-post, `RDT` store | 9.0 ns |
| `rx_poll_empty` | `receive` with nothing pending: one 32-bit load | 2.7 ns |

`benches/datapath.rs::probe_transmit` and `probe_receive` are the
`#[inline(never)]` entries a reader can inspect with `cargo asm`.

## Integrating

```text
let cfg = Config::for_pci(PciKey::read_from(&pci_config)).ok_or(..)?; // None: not in igb_pci_tbl; int_mode = Legacy to poll
let mut ctrl = Controller::new(bar0, cfg)?;               // reads only
ctrl.init_pci(&pci_config);                               // PCIe completion timeout (GCR v2)
ctrl.reset(hal).await?;                                   // igb_reset(); first call identifies the PHY
ctrl.validate_nvm_checksum(hal).await?; let mac = ctrl.read_mac_addr(hal).await?;
let tx = TxQueue::new(dma, ctrl.mmio_handle(), 0, 256)?; let rx = RxQueue::new(dma, ctrl.mmio_handle(), 0, 256, ctrl.rx_options())?;
ctrl.configure(hal, &mut tx, &mut rx, RxMode { .. }).await?;
rx.refill(buffers); rx.ring_doorbell(hal); ctrl.up(hal);
watchdog: let (ev, next) = ctrl.watchdog(hal).await?; schedule the next call at `next` (or now, after an LSC)
tx path:  let h = tx.transmit(hal, segments, flags)?;  ... tx.reclaim(hal, &h)
rx path:  while let Some(r) = rx.receive(hal) { ...; rx.post(addr); } rx.ring_doorbell(hal)
irq:      let ev = irq.take_irq(); (owner) ctrl.on_irq(ev); ... irq.rearm_queue(eims) / irq.rearm_other()
```

* `Config::for_pci` applies the `igb_pci_tbl` row and `igb_sw_init()`'s
  defaults (ITR 3, 2048-byte buffers, MSI-X, one RSS queue). The RSS key is
  the Microsoft verification key rather than Linux's random one, so hashes are
  reproducible; set `Config::rss_key` to randomise.
* After every `ICR` read the causes are auto-masked (`IAM`); re-arm with
  `rearm_queue` once the poll is done, as `igb_ring_irq_enable()` does.
* `RCTL.VFE` is on by default as in Linux; tagged frames pass only for VLAN
  ids in the table (`set_vlan_filter`; the Linux 8021q core always adds 0).
* QEMU's igb never sets `EECD.AUTO_RD`, so every reset logs "Auto Read Done
  did not complete" after 10 ms, exactly as Linux does there. Its SR-IOV VFs
  sit at devfn + 0x80, so the harness pins the PF at slot 2.
* `Hw::is_gone()` (a `STATUS` of all ones) turns into `Error::Gone`
  at the start of `reset` and the watchdog; the data path never blocks.

## Known gaps

* SerDes, SGMII and 1000BASE-KX ports (`igb_setup_serdes_link_82575()`, the
  PCS registers, `igb_set_sfp_media_type_82575()` over I2C, media auto-sense):
  `Controller::new` returns `Unsupported::SerdesLink`. Copper through the internal
  PHY (the common case and QEMU's) is complete.
* SFP module access is pure only (`sfp.rs` over the `sff` crate). Linux reads
  the module solely on non-copper media: `igb_set_sfp_media_type_82575()`
  runs at attach for the SGMII and PCIe-SerDes link modes, and
  `igb_get_module_info()`/`_eeprom()` return `-EOPNOTSUPP` on copper. Those
  ports are refused at attach, so a register sequence here (power the cage
  via `CTRL_EXT.SDP3_DATA`/`I2C_ENA`, poll `I2CCMD.READY` 200 × 50 µs, the
  3 × 100 ms identifier retry, restore `CTRL_EXT`) would have no caller and
  no QEMU coverage (QEMU's igb is copper-only); it lands with SerDes/SGMII
  attach, over these functions. Note for that author: Linux's
  `igb_get_module_info()` reads bytes 94 and 92 through
  `igb_read_phy_reg_i2c()` (a byte-swapped word) and keeps `& 0xFF`, while
  `igb_get_module_eeprom()` undoes the same swap with `be16_to_cpus()`; the
  two cannot both take the addressed byte, so the first probably reads
  bytes 95 and 93. Read the addressed bytes with `sfp_read` and decide with
  `sff::module_info`.
* The I210 flashless PLL workaround (`igb_pll_workaround_i210()`, which needs
  configuration-space writes around a PHY reset) is logged and skipped; the
  82575 no-EEPROM init script (`igb_reset_init_script_82575()`) likewise.
* SR-IOV and the PF/VF mailbox (`e1000_mbx.c`, `igb_vf_*`, `igb_msg_task`):
  register definitions and error codes only; VMDq pools beyond the PF's.
* EEE (`igb_set_eee_i350()`/`_i354()`), DMA coalescing (`igb_init_dmac()`),
  PTP/`SYSTIM`, thermal sensor, I210 Qav (`igb_setup_tx_mode()`), launch time,
  `igb_nfc_filter_*` (ethtool n-tuple), XDP/AF_XDP.
* The I210 `IGB_FLAG_NEED_LINK_UPDATE` one-second link debounce.
* NVM writes (`EEWR`, `igb_update_nvm_checksum`, I210 flash update); Wake-on-LAN,
  suspend/resume, runtime PM.
* `igb_update_stats()`'s software half (per-ring byte and packet totals,
  `tx_dropped`) is the caller's: `Controller::update_stats` does the
  register half only.
* Header split (`SRRCTL.DESCTYPE_HDR_SPLIT_ALWAYS`); Rx uses one buffer per
  descriptor and multi-descriptor frames.

## Cohesion pass 4

What changed, for a reader of an older tree:

* **Effects.** `Controller<M: Mmio>`, `TxQueue<M, D>`, `RxQueue<M, D>`; no
  `H::Mmio`/`H::Dma`. Control methods take `hal: &H` with `H: Sleep + Diag`
  (`up`/`mark_failed` only `Diag`, for the lifecycle event); data-path methods
  `B: Barrier`; register-only methods (`configure_msix`, `assign_vector`,
  `irq_enable`, `irq_disable`, `poke_rx`, `update_itr`, `get_hw_control`,
  `setup_mrqc`) take no `hal` at all. Queues hand their memory back with
  `into_buffers`.
* **Interrupts.** `handle_icr`/`rearm_*` became `IrqHandle::{take_irq,
  rearm_queue, rearm_other}` and `Controller::on_irq` (D5.2).
* **Watchdog.** `watchdog(hal) -> (LinkEvent, Instant)`: it never sleeps.
  Linux's 2 s `REMOTE_RX_STATUS` wait at gigabit link-up is a deadline 100 ms
  away until the partner is ready or the 2 s bound passes ("exceed max 2
  second" is logged as Linux does), so a link interrupt or a reset is never
  held off behind it.
* **Errors.** `hw::errors!`: `Error::{Timeout, Gone, Invalid, Unsupported,
  Device}` with typed `Unsupported::{SerdesLink, I2cPhy}` and
  `Fault::{Mdi, UnknownPhy, NvmChecksum, InvmWordNotFound}`; the
  `&'static str` variants, `SemaphoreBusy`, the never-built `Mailbox`,
  `PllLock`, `HardwareError` and `ResetBlocked` are gone. Semaphore failures
  are labelled timeouts. `Config::for_pci(PciKey) -> Option<Config>`.
* **Waits.** `Timeouts` (in `ctrl.rs`) holds `Bound`s; every wait is
  `hw::wait::{bit, until}` with a `Wait` label, so timeouts reach an observing
  caller as `Event::Waited` and need no log line. The two fixed IGP3 polls
  became `Timeouts::phy_force_poll_igp`; loops that cannot be a single
  register wait (autoneg, the `SW_FW_SYNC` retry) count `Bound`s.
* **Shared code** moved to `halos-intel-eth` (see its README); 14 Kani
  harnesses moved with it.
* **Lifecycle.** `State` is `hw::staged!` and every transition goes through
  `lifecycle::enter`.
* **Statistics** (phase 5). `Controller::update_stats` reads
  `igb_update_stats()`'s registers in Linux's order (`stats::{UPDATE, COPPER,
  TNCRS, TAIL, BMC2OS}`, the conditional lists chosen from `CTRL_EXT` and
  `MANC` as Linux does) into igc's `intel_eth::stats::HwStats`, which grew
  igb's fifteen extra counters; `HwStats::net` derives the interface
  counters. An update the device leaves during is discarded (`Error::Gone`).

Control-future sizes (`size_of_val`, x86_64, debug, over `hw::testing::ZeroMmio`
and `NopHal`): `reset` 1304 B, `watchdog` 1536 B, `read_mac_addr` 904 B
(`tests/bringup.rs::control_futures_are_send`).
