# pure-e1000e

A pure, verified, `no_std` driver for Intel's e1000e gigabit Ethernet family.
It is the hardware knowledge of Linux `drivers/net/ethernet/intel/e1000e/`
(register map, descriptor formats, reset and initialisation ordering, PHY and
NVM access protocols, flow-control resolution, the ICH/PCH workarounds,
interrupt moderation, every timeout, the PCI id and flag tables) expressed as
state machines over plain data, with every effect on the world behind a trait
the caller implements. No allocation, no locks, no atomics, no `unsafe`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the 82574L model under `wasmtime`
(`crates/pure-e1000e-model/examples/e1000e_wasm_demo.rs`) and QEMU's
`-device e1000e` on bare-metal aarch64 (`crates/boot-qemu`, scenario
`e1000e_arp_roundtrip`).

## Scope

| Implemented | Where |
|-------------|-------|
| Register map with Linux names (`CTRL STATUS EECD EERD CTRL_EXT MDIC FC* FEXTNVM* KMRNCTRLSTA ICR ITR ICS IMS IMC EIAC IAM IVAR EITR LTRV RCTL TXCW RXCW TCTL TIPG AIT LEDCTL EXTCNF_* PHY_CTRL PBA PBS PBECCSTS EEMNGCTL FCRTL/H RDTR RADV TIDV TADV PCS_* RXCSUM RFCTL WUC WUFC MANC GCR* SWSM H2ME FWSM SWSM2 FCRTV_PCH CRC_OFFSET STRAP`, per-queue `RDBAL..RXDCTL`, `TDBAL..TARC`, `RAL/RAH/SHRAL/SHRAH/MTA/VFTA/RETA/RSSRK`, statistics, ICH flash `GFPREG HSFSTS HSFCTL FADDR FDATA0`) as `Reg` consts and `bitfield!` types | `regs.rs` |
| Tx descriptors (legacy, context, data; TSO and checksum context encoders), Rx descriptors (legacy, extended, packet-split writeback), status/error decode, `e1000_rx_checksum()` verdict | `wire/` |
| Tx ring: `e1000_xmit_frame()` as a pure descriptor fill over `(BusAddr, len)` segments with the `tx_fifo_limit` chunking, the `+2` gap of `e1000_maybe_stop_tx()`, `RS` only on the last descriptor, handle-based in-order reclaim, `TDT` verify (`FLAG2_PCIM2PCI_ARBITER_WA`) | `tx.rs` |
| Rx ring: refill from caller `BusAddr`s, `RDT` doorbell, `e1000_clean_rx_irq()` loop body (fragment discarding, frame errors, FCS length adjust), both descriptor formats, `RCTL.BSIZE/BSEX` encoding | `rx.rs` |
| Interrupts: `ICR` decode, `IMS/IMC/ICS`, 82574 MSI-X (`IVAR`, `EITR`, `EIAC`, `EIAME`), `e1000e_update_itr()`/`e1000_set_itr()`/`e1000e_update_simple_itr()` and the `1e9/(itr*256)` encodings as pure functions | `irq.rs` |
| MAC: RAR/MTA/VFTA programming, `e1000_hash_mc_addr()`, speed/duplex, collision distance, copper/fiber/serdes link checks, generic link setup, forced speed/duplex, IEEE pause resolution, watermarks and PBA sizing from `e1000e_reset()`, PCIe master disable, auto-read-done, LEDs, adaptive IFS, counters | `mac.rs` |
| PHY: `MDIC` read/write with `READY`/`ERROR`/offset checks and the MTP/PTP retry, IGP/M88/BM/BM2/HV paging (reg 22 / reg 31 shifted), the BM/HV wakeup page (769.17.2 then 0x11/0x12), `KMRNCTRLSTA`, id detection and `e1000e_get_phy_type_from_id()`, address determination, `e1000e_phy_has_link_generic()`, reset block, `e1000e_phy_hw_reset_generic()`, cfg-done variants, soft reset, DSP reset, power up/down, master/slave, M88/IGP/82577 copper setup, autoneg advertisement with flow control, downshift, polarity, cable length (M88, IGP2 table), IGP3 init script | `phy.rs` |
| NVM: EEPROM geometry from `EECD` (`e1000_init_nvm_params_82571`), `EERD` reads, ICH flash reads (`HSFSTS/HSFCTL` cycle, bank detection, SPT 32-bit path), checksum (with the TGP exception), MAC address from `RAR[0]` and NVM words, alternate MAC address pointer, init-control word 0x0F flow control, LED defaults, 82574 manageability mode | `nvm.rs`, `ich8lan.rs` |
| Semaphores as protocols per MAC: `SWSM.SMBI/SWESMBI` (`e1000_get_hw_semaphore_82571/82573`), `EXTCNF_CTRL.SWFLAG` (82574 MDIO ownership, ICH `acquire_swflag`), `EECD.REQ/GNT` | `sem.rs` |
| 82571/82572/82573/82574/82583: `reset_hw`, `init_hw`, `initialize_hw_bits`, SMBI clear on init, PHY id, cfg-done, VFTA clear, copper and fiber/serdes link setup, the 82571 serdes state machine, LPLU (82571, 82574 D0/D3), `e1000_check_phy_82574()`, LED on, manageability mode | `i82571.rs` |
| ICH8/9/10, PCH, PCH2, PCH-LPT, SPT, CNP, TGP, ADP, MTP, PTP: `reset_hw` (`PHY_RST`/`PHYRA` dance, `lan_init_done`, `gate_hw_phy_config`), `init_hw`, `initialize_hw_bits`, `check_for_copper_link` (K1 gig/LV/LPT workarounds, SMBus/PCIe mode, `platform_pm_pch_lpt` LTR), `get_link_up_info`, SW/OEM config from NVM (`sw_lcd_config`, `oem_bits_config`), `write_smbus_addr`, `set_mdio_slow_mode_hv`, HV/LV PHY workarounds, `phy_is_accessible_pchlan`, `toggle_lanphypc`, `init_phy_workarounds_pchlan`, `force_smbus`, ULP enable/disable, EEE (`set_eee_pchlan`, EMI registers), LPLU D0/D3, `kmrn_lock_loss_workaround`, `gig_downshift_workaround`, `igp3_phy_powerdown_workaround`, `link_stall_workaround_hv`, PCH/LPT RAR sets and `rar_get_count`, `copy_rx_addrs_to_phy`, `lv_jumbo_workaround`, PCH LEDs | `ich8lan.rs` |
| Control path: `Controller` (`new` only reads; `reset` = probe-time fixups + `e1000e_reset()`), `configure` (`e1000_configure()`: rx mode, Tx, `RCTL`, Rx), `up`/`down`, MSI-X setup, `handle_icr`/re-arm, ITR updates, `watchdog` (the link half of `e1000_watchdog_task()`), PHY power, LPLU, NVM/PHY access, `Timeouts::LINUX` | `ctrl.rs`, `hw.rs` |
| `e1000_pci_tbl` (113 rows) to `board` to `e1000_info` (`FLAG_*`/`FLAG2_*`, PBA, max frame) as const data, plus the `get_variants` refinements | `quirks.rs` |

### Linux files covered

* `netdev.c`: `e1000_probe` (hardware half), `e1000e_reset`, `e1000_configure`,
  `e1000_configure_tx`, `e1000_setup_rctl`, `e1000_configure_rx`,
  `e1000e_set_rx_mode`, `e1000e_write_uc_addr_list`, `e1000e_write_mc_addr_list`,
  `e1000e_up`, `e1000e_down`, `e1000e_flush_descriptors`, `e1000_flush_desc_rings`,
  `e1000_configure_msix`, `e1000_irq_enable/disable`, `e1000_intr`, `e1000_msix_other`,
  `e1000_update_itr`, `e1000_set_itr`, `e1000e_write_itr`, `e1000_watchdog_task`
  (link part), `e1000e_has_link`, `e1000_xmit_frame`, `e1000_tx_map`, `e1000_tx_queue`,
  `e1000_tso`, `e1000_tx_csum`, `e1000_maybe_stop_tx`, `e1000e_update_tdt_wa`,
  `e1000e_update_rdt_wa`, `e1000_clean_tx_irq`, `e1000_clean_rx_irq`,
  `e1000_rx_checksum`, `e1000_vlan_rx_add_vid/kill_vid`, `e1000e_trigger_lsc`,
  `e1000e_get_hw_control`, `e1000e_release_hw_control`, `e1000e_power_up_phy`,
  `e1000_power_down_phy`, `e1000_pci_tbl`.
* `mac.c`, `phy.c`, `nvm.c`, `82571.c`, `ich8lan.c`, `manage.c` (mng mode checks),
  `param.c` (defaults), `hw.h`, `regs.h`, `defines.h`, `e1000.h` (flags),
  `phy.h`, `ich8lan.h`, `82571.h`, `nvm.h`, `mac.h`.

## Layout and ownership

```text
src/lib.rs      crate docs: layers, ownership, the concurrency contract, waiting, kernel wiring
src/regs.rs     register map (`Reg` consts, `bitfield!` types), queue register arithmetic
src/wire/       tx.rs rx.rs: descriptor codecs (pure, usable alone)
src/tx.rs       TxQueue (a pure_hw::DescRing): descriptor fill, doorbell, handle-based reclaim (sync, #[inline])
src/rx.rs       RxQueue (a pure_hw::DescRing): refill, doorbell, receive (sync, #[inline])
src/irq.rs      interrupt causes, MSI-X vectors, ITR as pure functions
src/mac.rs      Mac: filters, flow control, link detection, generic link setup
src/phy.rs      Phy: MDIC, paging, wakeup page, autoneg, cable/polarity
src/nvm.rs      Nvm: EERD reads, checksum, MAC address, configuration words
src/sem.rs      Semaphore: SWSM / EXTCNF_CTRL / EECD protocols per MAC
src/i82571.rs   82571-family reset/init/link and quirks
src/ich8lan.rs  ICH/PCH reset/init/link, flash NVM, K1/ULP/LPLU/EEE
src/ctrl.rs     Controller, Config, State, LinkEvent, RxMode (async control path)
src/hw.rs       Hw (borrowed register/clock context), Timeouts::LINUX
src/quirks.rs   Quirks (pure_hw::flags!), MacType, Board, BoardInfo, PCI_ID_TABLE
src/error.rs    Error, Wait, SemaphoreKind, Invalid
src/proofs.rs   Kani harnesses (cfg(kani))
tests/          scenario tests against pure-e1000e-model through pure-sim
benches/        criterion data-path benchmark against pure_hw::NopHal + ArrayMmio
```

Ownership follows the hardware's units of exclusive access:

* `Controller<H>` owns the register handle and composes `Mac`, `Phy`, `Nvm`,
  `Semaphore`, `IchState` and `Itr`. One task drives it (`&mut self` async).
* `TxQueue<H>` owns one transmit ring's descriptor memory and a handle for
  `TDT`; `RxQueue<H>` likewise for `RDT`. Each is independently ownable, so a
  kernel can put them under different locks or on different CPUs.
* Frame buffers belong to the caller: transmit takes `pure_hw::Segment { addr, len }`
  iterators and returns a `TxHandle` the caller keeps until `reclaim`; receive
  takes `BusAddr`s to post and returns the `Slot` each frame landed in. The
  driver never reads or writes payload.
* The driver issues every `Fence`: `DmaWrite` before each doorbell, `DmaRead`
  after seeing `DD`. The caller only implements `Hal::fence`.

`Controller::new` reads `STATUS`, `EECD`, `CTRL_EXT`, `FWSM` (and the flash
geometry on ICH parts) and writes nothing. The register writes Linux does at
probe time (SMBI clear, `AUPDEN` clear, PHY identification) happen on the first
`reset()`, as does the `e1000e_read_mac_addr()` step so that `init_rx_addrs()`
never clears `RAR[0]` with an unknown address.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire/` codecs | T3 | Kani: legacy/context/data Tx and legacy/extended Rx descriptors round-trip for all field values (`legacy_tx_desc_roundtrip`, `context_desc_roundtrip`, `data_desc_roundtrip`, `rx_desc_roundtrips`); proptest round-trips; unit tests against `E1000_TXD_*`/`E1000_RXD_*` constants |
| `mac::mc_hash`, `rar_words` | T3 | Kani: hash within `mta_reg_count * 32` for every filter type and address (`mc_hash_in_range`); RAR words round-trip with `AV` set (`rar_words_roundtrip`) |
| `nvm::checksum_word` | T3 | Kani: the word it returns completes any 63-word image to `NVM_SUM` (`nvm_checksum_word_completes_image`) |
| `mac::resolve_fc` | T3 | Kani: the IEEE 802.3 table (`fc_resolution_properties`): `Full` only with both PAUSE bits, asymmetric cases, `None` when the partner advertises nothing |
| `irq::update_itr`, `eitr_value` | T3 | Kani: total over all inputs, result is a valid `LatencyRange`, `EITR` values stay in range (`update_itr_total`) |
| `regs` queue arithmetic, `phy::PhyReg` packing | T3 | Kani: `RDBAL(n)..TDT(n)` offsets for n in 0..2 match Linux, `PhyReg::new(page, reg)` packs/unpacks like `(page << PHY_PAGE_SHIFT) | reg` (`queue_register_layout`, `phy_reg_packing`) |
| `tx::descriptors_needed` | T3 | Kani: equals `ctx + 1 + sum(ceil(len / limit))` for any segments (`descriptors_needed_is_sum_of_chunks`) |
| `TxQueue`, `RxQueue` | T2 | Scenario tests against the 82574L model: single and multi-segment transmit, FIFO chunking, checksum and TSO contexts, ring full and the `+2` gap, in-order reclaim, wraparound, receive in both formats, overrun, frame errors vs `rx_all`, fragment discarding, `TDT` verify; unit tests over `HostDma` |
| `Controller` bring-up, link, filters, interrupts | T2 | Scenario tests: attach writes nothing, reset/NVM/MAC, `flush_desc_rings` reading `PCICFG_DESC_RING_STATUS` (nothing flushed when clear, the Tx then Rx flush when set), `flush_desc_rings` reading `PCICFG_DESC_RING_STATUS` (nothing flushed when clear; the Tx then Rx flush when set), watchdog link up/down/flaps, MSI-X and legacy ITR programming, promiscuous/multicast/unicast filters, down/reset/up, PHY and NVM access |
| Fault handling | T2 | MDIC never ready (96 ms, `Wait::MdicReady`), MDIC error and wrong-register, bad NVM checksum, `EERD` never done, firmware holding the MDIO flag, `AUTO_RD` never set, master disable pending (non-fatal), dropped `TDT` with and without `verify_tail`, device vanishing (before and after bring-up), hung PHY detected over two watchdog runs, shortened `Timeouts`, slow MDIC/EERD |
| Timeouts, flags, tables | T1 | Unit tests: every `Timeouts::LINUX` field against its Linux loop bound, `FLAG_*`/`FLAG2_*` bit positions, 113 PCI id rows, `get_variants` refinements, `e1000e_reset()` watermark arithmetic, `e1000e_update_itr` cases |
| Whole stack | T2+ | `e1000e_wasm_demo` under `wasmtime`; `boot-qemu` on aarch64 against QEMU's e1000e: ARP for the user-net gateway and its reply |

`scripts/kani.sh -p pure-e1000e` runs the 12 harnesses. The `no_std`,
no-`unsafe`, no-allocation claim is checked by the `wasm32-unknown-unknown` and
`x86_64-unknown-none` builds in `scripts/check.sh`.

## Performance

`cargo bench -p pure-e1000e` (criterion, `NopHal<ArrayMmio, HostDma<Vec<u8>>>`,
x86_64, one frame per iteration, release profile):

| Benchmark | What it measures | Time |
|-----------|------------------|------|
| `tx_enqueue_kick` | one 1514-byte segment: legacy descriptor, fence, `TDT` store | 13.9 ns |
| `tx_enqueue_kick_csum` | the same with a checksum context descriptor in front | 15.4 ns |
| `tx_transmit_reclaim` | transmit, fake `DD`, reclaim (head advance) | 10.1 ns |
| `tx_reclaim_pending` | reclaim of an unfinished handle: one byte load | 1.03 ns |
| `rx_receive_repost` | extended writeback decode, re-post, `RDT` store | 5.95 ns |
| `rx_poll_empty` | `receive` with nothing pending: one 32-bit load | 1.92 ns |

`scripts/asm-check.sh` asserts the `pure-hw` primitives underneath compile to
single memory instructions; `benches/datapath.rs::probe_transmit` is the
`#[inline(never)]` entry a reader can inspect with `cargo asm`.

## Integrating

```text
Controller::new(bar0, flash, Config::for_pci_config(&pci_config)?)   // reads only; or Config::for_pci(id)
ctrl.reset(hal).await?                                   // e1000e_reset(); first call also identifies the PHY
ctrl.validate_nvm_checksum(hal).await?; let mac = ctrl.read_mac_addr(hal).await?;
let tx = TxQueue::new(dma, bar0, 0, 256)?; let rx = RxQueue::new(dma, bar0, 0, 256, ctrl.rx_options())?;
ctrl.configure(hal, &mut tx, &mut rx, RxMode { .. }).await?;
rx.refill(buffers); rx.ring_doorbell(hal)?; ctrl.up(hal);
loop (every ~2 s, or on LSC): match ctrl.watchdog(hal).await? { LinkEvent::Up{..} => carrier on, .. }
tx path:  let h = tx.transmit(hal, segments, flags)?;  ... tx.reclaim(hal, &h)
rx path:  while let Some(rx) = rx.receive(hal) { ...; rx.post(addr); } rx.ring_doorbell(hal)?
irq:      let ev = ctrl.handle_icr(hal); ... ctrl.rearm_queue(hal, causes)
```

* `Config::for_pci` applies the `e1000_pci_tbl` row and Linux's module-parameter
  defaults (`InterruptThrottleRate=3`, `TxIntDelay=8`, `RxIntDelay=0`,
  `CrcStripping` on, MSI-X where the part has it). Set `int_mode = Legacy` to
  poll.
* The watchdog is a step function: the caller schedules it (Linux: every 2 s
  and after each LSC interrupt). `LinkEvent::ResetRequired` and
  `Error::PhyHung` mean "down, reset, configure, up".
* QEMU 11's e1000e splits the FCS into its own descriptor when `RCTL.SECRC` is
  clear; with Linux's default `CrcStripping` (the crate's default) that path is
  never taken. The same QEMU does not recompute `PBA.TXA` when `PBA` is
  written; `mac::tx_fifo_limit` reproduces Linux's u32 arithmetic so the limit
  comes out as 24 KiB there, as it does for Linux.
* `Hw::is_gone()` (a `STATUS` of all ones) turns into `Error::ControllerGone` at
  the start of every control-path operation; data-path functions never block.

## Known gaps

* 80003ES2LAN (`80003es2lan.c`): `Controller::new` returns
  `Error::Unsupported`. The GG82563 PHY and Kumeran link setup are not ported.
* Packet-split receive (`e1000_clean_rx_irq_ps`, `PSRCTL`): the 32-byte
  descriptor codec exists; the ring only drives the 16-byte formats.
* Jumbo receive across buffers (`e1000_clean_jumbo_rx_irq`): frames longer
  than the posted buffer are dropped as fragments, like `e1000_clean_rx_irq`.
* NVM writes (`EEWR`, SPI bit-banging, flash write/erase cycles, `e1000e_update_nvm_checksum`).
* PTP/`SYSTIM`, hardware timestamps beyond requesting them, `e1000e_systim_reset`.
* Manageability VLAN (`e1000_update_mng_vlan`), `e1000_init_manageability_pt`,
  `e1000e_igp3_phy_powerdown_workaround_ich8lan` callers around suspend.
* RSS (`RETA/RSSRK` registers exist; no configuration), multiple queues per
  direction beyond index 1, Wake-on-LAN programming, suspend/resume (`__e1000_shutdown`),
  runtime PM, `e1000e_pm_*`.
* `e1000_flush_desc_rings` is `Controller::flush_desc_rings(hal, tx, &pci_config)`,
  reading `PCICFG_DESC_RING_STATUS` through the caller's `pure_hw::PciConfig`;
  Linux calls it from `e1000e_reset` on SPT+ only, so the caller decides when.
* The LTR capability values for `platform_pm_pch_lpt` come from PCI config space;
  the caller provides them through `IchState::ltr_max`.
* Statistics (`e1000e_update_stats`) are left to the caller: the offsets are in
  `regs::stats` and the counters are read-to-clear.
