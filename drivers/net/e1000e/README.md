# halos-e1000e

A pure, verified, `no_std` driver for Intel's e1000e gigabit Ethernet family.
It is the hardware knowledge of Linux `drivers/net/ethernet/intel/e1000e/`
(register map, descriptor formats, reset and initialisation ordering, PHY and
NVM access protocols, flow-control resolution, the ICH/PCH workarounds,
interrupt moderation, every timeout, the PCI id and flag tables) expressed as
state machines over plain data, with every effect on the world behind a trait
the caller implements. No allocation, no locks, no atomics, no `unsafe`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the 82574L model under `wasmtime`
(`drivers/net/e1000e/model/examples/e1000e_wasm_demo.rs`) and QEMU's
`-device e1000e` on bare-metal aarch64 (`harness/boot-qemu`, scenario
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
| NVM: EEPROM geometry from `EECD` (`e1000_init_nvm_params_82571`), `EERD` reads, ICH flash reads (`HSFSTS/HSFCTL` cycle, bank detection, SPT 32-bit path), checksum (with the TGP exception), MAC address from `RAR[0]` and NVM words, alternate MAC address pointer, init-control word 0x0F flow control, LED defaults, 82574 manageability mode | `nvm.rs`, `pch/flash.rs` (EERD and checksum arithmetic: `intel_eth::nvm`) |
| Semaphores as protocols per MAC: `SWSM.SMBI/SWESMBI` (`e1000_get_hw_semaphore_82571/82573`), `EXTCNF_CTRL.SWFLAG` (82574 MDIO ownership, ICH `acquire_swflag`), `EECD.REQ/GNT` (the `SWSM` and grant protocols are `intel_eth::sem`, with the 82571's tolerant `SMBI` policy) | `sem.rs` |
| 82571/82572/82573/82574/82583: `reset_hw`, `init_hw`, `initialize_hw_bits`, SMBI clear on init, PHY id, cfg-done, VFTA clear, copper and fiber/serdes link setup, the 82571 serdes state machine, LPLU (82571, 82574 D0/D3), `e1000_check_phy_82574()`, LED on, manageability mode | `lan.rs` |
| ICH8/9/10, PCH, PCH2, PCH-LPT, SPT, CNP, TGP, ADP, MTP, PTP: `reset_hw` (`PHY_RST`/`PHYRA` dance, `lan_init_done`, `gate_hw_phy_config`), `init_hw`, `initialize_hw_bits`, `check_for_copper_link` (K1 gig/LV/LPT workarounds, SMBus/PCIe mode, `platform_pm_pch_lpt` LTR), `get_link_up_info`, SW/OEM config from NVM (`sw_lcd_config`, `oem_bits_config`), `write_smbus_addr`, `set_mdio_slow_mode_hv`, HV/LV PHY workarounds, `phy_is_accessible_pchlan`, `toggle_lanphypc`, `init_phy_workarounds_pchlan`, `force_smbus`, ULP enable/disable, EEE (`set_eee_pchlan`, EMI registers), LPLU D0/D3, `kmrn_lock_loss_workaround`, `gig_downshift_workaround`, `igp3_phy_powerdown_workaround`, `link_stall_workaround_hv`, PCH/LPT RAR sets and `rar_get_count`, `copy_rx_addrs_to_phy`, `lv_jumbo_workaround`, PCH LEDs | `pch/` (`flash`, `phy`, `power`, `link`, `filters`) |
| Control path: `Controller` (`new` only reads; `reset` = probe-time fixups + `e1000e_reset()`), `configure` (`e1000_configure()`: rx mode, Tx, `RCTL`, Rx), `up`/`down`, MSI-X setup, `irq_handle`/`take_irq`/`on_irq`, ITR updates, `watchdog` (the link half of `e1000_watchdog_task()`, returning its next deadline), PHY power, LPLU, NVM/PHY access, `Timeouts::LINUX`, `Retries::LINUX`, `Detected` | `ctrl.rs`, `irq.rs`, `ctx.rs` |
| Per-MAC-type behaviour: one `Chip` row per `enum e1000_mac_type` (sequence family, PHY scheme, semaphores, NVM path, RAR/MTA sizes, flow-control profile, LPLU and manageability variants, init errata bits, ICR layout) | `chip.rs` |
| `e1000_pci_tbl` (113 rows) to `board` to `e1000_info` (the configuration `FLAG_*`/`FLAG2_*` bits, PBA, max frame) as const data, plus the `get_variants` refinements | `quirks.rs` |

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
src/lib.rs      crate docs: layers, ownership, the concurrency contract, waiting, lifecycle, kernel wiring
src/regs.rs     register map: an hw::regs! map `E1000E` (names for probe::decode, `unordered` interrupt masks), bitfield! types
src/wire/       tx.rs rx.rs: descriptor codecs (pure, usable alone)
src/tx.rs       TxQueue<M, D> (a hw::DescRing): descriptor fill, doorbell, handle-based reclaim (sync, #[inline], B: Barrier)
src/rx.rs       RxQueue<M, D> (a hw::DescRing): refill, doorbell, receive (sync, #[inline], B: Barrier)
src/irq.rs      IrqHandle<M> (take_irq), interrupt causes, MSI-X vectors, ITR as pure functions
src/chip.rs     Chip: one row per MAC type; every `switch (mac.type)` of Linux as a column
src/mac.rs      Mac: filters, flow control, link detection, generic link setup
src/phy.rs      Phy: MDIC, paging, wakeup page, autoneg, cable/polarity
src/nvm.rs      Nvm: geometry, EERD reads (intel_eth::nvm), checksum, MAC address, configuration words
src/sem.rs      Semaphore: intel_eth::sem (SWSM, EECD grant) plus EXTCNF_CTRL MDIO ownership / SWFLAG
src/lan.rs      82571/82572/82573/82574/82583 reset, init, link
src/pch/        ICH/PCH by concern: flash (NVM), phy (bring-up, workarounds), power (EEE, K1, ULP),
                link (reset, init, link), filters (SHRA, LEDs, manageability)
src/ctrl.rs     Controller<M>, Config, Timeouts, Retries, Detected, State (hw::staged!), LinkEvent, RxMode
src/ctx.rs      Hw: the borrowed environment (hal, regs, flash window, bounds, retries)
src/quirks.rs   Quirks (hw::flags!, configuration only), MacType, Board, BoardInfo, PCI_ID_TABLE
src/error.rs    hw::errors! vocabulary (Wait, Invalid, Unsupported, Fault), SemaphoreKind, Step
src/proofs.rs   Kani harnesses (cfg(kani))
tests/          scenario tests against halos-e1000e-model through halos-sim
benches/        criterion data-path benchmark against hw::NopHal + ArrayMmio + HostDma
```

Dependencies (D2): `hw`, `eth` (spec: `FcMode`, `Speed`/`Duplex`, the
CRC, the MII bits, pause resolution) and `intel-eth` (family: `EERD`, the
NVM checksum, `RAR`/multicast hash, the `MDIC` command encoding and the
`Mdic`/`Rah` layouts, the `SWSM`/`EECD` semaphore protocol, Intel pause
advertisement).

Ownership follows the hardware's units of exclusive access, in three
contexts (D5.2):

* control: `Controller<M>` owns the register handle and composes `Mac`,
  `Phy`, `Nvm`, `Semaphore`, `IchState`, `Itr`, the `Chip` row and the
  `Detected` run-time findings. One task drives it (`&mut self` async,
  `H: Sleep + Diag`).
* data: `TxQueue<M, D>` owns one transmit ring's descriptor memory and a
  handle for `TDT`; `RxQueue<M, D>` likewise for `RDT`. Each is
  independently ownable and needs only `B: Barrier`; `into_buffers()`
  gives the memory back at teardown.
* irq: `IrqHandle<M>` (`ctrl.irq_handle()`, `M: Clone`) reads and acks
  `ICR` with no `hal`; the owner applies the result with `ctrl.on_irq(&irq)`.
* Frame buffers belong to the caller: transmit takes `hw::Segment { addr, len }`
  iterators and returns a `TxHandle` the caller keeps until `reclaim`; receive
  takes `BusAddr`s to post and returns the `Slot` each frame landed in. The
  driver never reads or writes payload.
* The driver issues every `Fence`: `DmaWrite` before each doorbell, `DmaRead`
  after seeing `DD`. The caller only implements `Barrier::fence`.

`Controller::new` reads `STATUS`, `EECD`, `CTRL_EXT`, `FWSM` (and the flash
geometry on ICH parts) and writes nothing. The register writes Linux does at
probe time (SMBI clear, `AUPDEN` clear, PHY identification) happen on the first
`reset()`, as does the `e1000e_read_mac_addr()` step so that `init_rx_addrs()`
never clears `RAR[0]` with an unknown address.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire/` codecs | T3 | Kani: legacy/context/data Tx and legacy/extended Rx descriptors round-trip for all field values (`legacy_tx_desc_roundtrip`, `context_desc_roundtrip`, `data_desc_roundtrip`, `rx_desc_roundtrips`); proptest round-trips; unit tests against `E1000_TXD_*`/`E1000_RXD_*` constants |
| `mac::mc_hash`, `rar_words` (now `intel_eth::filters`, proved through this crate's path) | T3 | Kani: hash within `mta_reg_count * 32` for every filter type and address (`mc_hash_in_range`); RAR words round-trip with `AV` set (`rar_words_roundtrip`) |
| `nvm::checksum_word` | T3 | Kani: the word it returns completes any 63-word image to `NVM_SUM` (`nvm_checksum_word_completes_image`) |
| `mac::resolve_fc` | T3 | Kani: the IEEE 802.3 table (`fc_resolution_properties`): `Full` only with both PAUSE bits, asymmetric cases, `None` when the partner advertises nothing |
| `irq::update_itr`, `eitr_value` | T3 | Kani: total over all inputs, result is a valid `LatencyRange`, `EITR` values stay in range (`update_itr_total`) |
| `regs` queue arithmetic, `phy::PhyReg` packing | T3 | Kani: `RDBAL(n)..TDT(n)` offsets for n in 0..2 match Linux, `PhyReg::new(page, reg)` packs/unpacks like `(page << PHY_PAGE_SHIFT) | reg` (`queue_register_layout`, `phy_reg_packing`) |
| `tx::descriptors_needed` | T3 | Kani: equals `ctx + 1 + sum(ceil(len / limit))` for any segments (`descriptors_needed_is_sum_of_chunks`) |
| `TxQueue`, `RxQueue` | T2 | Scenario tests against the 82574L model: single and multi-segment transmit, FIFO chunking, checksum and TSO contexts, ring full and the `+2` gap, in-order reclaim, wraparound, receive in both formats, overrun, frame errors vs `rx_all`, fragment discarding, `TDT` verify; unit tests over `HostDma` |
| `Controller` bring-up, link, filters, interrupts | T2 | Scenario tests: attach writes nothing, reset/NVM/MAC, `flush_desc_rings` reading `PCICFG_DESC_RING_STATUS` (nothing flushed when clear, the Tx then Rx flush when set), `flush_desc_rings` reading `PCICFG_DESC_RING_STATUS` (nothing flushed when clear; the Tx then Rx flush when set), watchdog link up/down/flaps, MSI-X and legacy ITR programming, promiscuous/multicast/unicast filters, down/reset/up, PHY and NVM access |
| Fault handling | T2 | MDIC never ready (96 ms, `Wait::MdicReady`), MDIC error and wrong-register, bad NVM checksum, `EERD` never done, firmware holding the MDIO flag, `AUTO_RD` never set, master disable pending (non-fatal), dropped `TDT` with and without `verify_tail`, device vanishing (before and after bring-up), hung PHY detected over two watchdog runs, shortened `Timeouts`, slow MDIC/EERD |
| Memory ordering | T2 | `tests/audit.rs`: `probe::audit::fences` and `probe::audit::sync` are empty over bring-up, link, one frame each way, Tx reclaim, Rx re-post, and down/reset/reconfigure, against the `E1000E` map |
| Surprise removal | T2 | `tests/gone.rs`: the register block behind `probe::Faulty` with `GoneAfter { accesses: k }` for every `k` over attach, reset, NVM checksum, MAC address, rings, `configure`, `up` and the watchdog to link (about 1,400 points): every run ends in an error of kind `Gone`, and no step that ran into the removal returns `Ok` |
| `stats` plan (`e1000e_update_stats`) | T3 | Per-family read plan over `intel_eth::stats` (`HEAD`, half-duplex MAC list with or without `TNCRS`, or the PHY statistics page under the PHY semaphore on PCH, `TAIL`, `PBECCSTS` on LPT+). Kani: plan rows follow the family (`stats_plans_follow_the_family`), `PBECCSTS` split (`ecc_counts_split_pbeccsts`), deltas recover what an update added (`deltas_recover_what_an_update_added`); proptests of `add_phy`, `Deltas`, `EccErrors` against models; `tests/stats.rs` against the model: full and half duplex (82574: no `TNCRS`), clear-on-read, deltas, no link, `Gone` mid-update; the update is in the audit scenario and the removal sweep |
| `chip` table | T3 | Kani: every row sits at its `MacType` index, and the 82571-only and ICH-only columns never mix, `icr_ecc` iff PCH-LPT+, RAR counts fit (`chip_rows_are_indexed_by_mac_type`, `chip_rows_are_consistent`); unit test of rows against Linux `init_*_params` |
| Timeouts, flags, tables | T1 | Unit tests: every `Timeouts::LINUX` field against its Linux loop bound, `FLAG_*`/`FLAG2_*` bit positions, 113 PCI id rows, `get_variants` refinements, `e1000e_reset()` watermark arithmetic, `e1000e_update_itr` cases |
| Whole stack | T2+ | `e1000e_wasm_demo` under `wasmtime`; `boot-qemu` on aarch64 against QEMU's e1000e: ARP for the user-net gateway and its reply |

`scripts/kani.sh -p e1000e` runs the 17 harnesses (12 before cohesion pass 4, plus the two over the `chip` table and the three over `stats`). 108 unit, property and scenario tests in the driver, 2 in the model; a `control_futures_are_send` test checks the main control futures are `Send` over a `Sync` register stub. The `no_std`,
no-`unsafe`, no-allocation claim is checked by the `wasm32-unknown-unknown` and
`x86_64-unknown-none` builds in `scripts/check.sh`.

## Performance

`cargo bench -p e1000e` (criterion, `NopHal` + `ArrayMmio` + `HostDma<Vec<u8>>`,
x86_64, one frame per iteration, release profile; measured before cohesion
pass 4, whose data-path change is only the generic parameters):

| Benchmark | What it measures | Time |
|-----------|------------------|------|
| `tx_enqueue_kick` | one 1514-byte segment: legacy descriptor, fence, `TDT` store | 13.9 ns |
| `tx_enqueue_kick_csum` | the same with a checksum context descriptor in front | 15.4 ns |
| `tx_transmit_reclaim` | transmit, fake `DD`, reclaim (head advance) | 10.1 ns |
| `tx_reclaim_pending` | reclaim of an unfinished handle: one byte load | 1.03 ns |
| `rx_receive_repost` | extended writeback decode, re-post, `RDT` store | 5.95 ns |
| `rx_poll_empty` | `receive` with nothing pending: one 32-bit load | 1.92 ns |

`scripts/asm-check.sh` asserts the `halos-hw` primitives underneath compile to
single memory instructions; `benches/datapath.rs::probe_transmit` is the
`#[inline(never)]` entry a reader can inspect with `cargo asm`.

## Integrating

```text
let cfg = Config::for_pci(PciKey::read_from(&pci_config)).ok_or(..)?;   // None: not in e1000_pci_tbl
let mut ctrl = Controller::new(bar0, flash, cfg)?;                   // reads only
ctrl.reset(hal).await?                                   // e1000e_reset(); first call also identifies the PHY
ctrl.validate_nvm_checksum(hal).await?; let mac = ctrl.read_mac_addr(hal).await?;
let tx = TxQueue::new(dma, bar0, 0, 256)?; let rx = RxQueue::new(dma, bar0, 0, 256, ctrl.rx_options())?;
ctrl.configure(hal, &mut tx, &mut rx, RxMode { .. }).await?;
rx.refill(buffers); rx.ring_doorbell(hal)?; ctrl.up(hal); let irq = ctrl.irq_handle();
watchdog: let (ev, next) = ctrl.watchdog(hal, now).await?;   // run again at `next` (2 s) or after an LSC
tx path:  let h = tx.transmit(hal, segments, flags)?;  ... tx.reclaim(hal, &h)
rx path:  while let Some(rx) = rx.receive(hal) { ...; rx.post(addr); } rx.ring_doorbell(hal)?
irq:      let i = irq.take_irq(); ... ctrl.on_irq(&i); irq.rearm_queue(causes)
teardown: let (ring, regs) = tx.into_buffers();
```

* `Config::for_pci` applies the `e1000_pci_tbl` row and Linux's module-parameter
  defaults (`InterruptThrottleRate=3`, `TxIntDelay=8`, `RxIntDelay=0`,
  `CrcStripping` on, MSI-X where the part has it). Set `int_mode = Legacy` to
  poll.
* The watchdog is timer-shaped work that returns its schedule instead of
  sleeping: `watchdog(hal, now)` yields the event and the next deadline
  (`Timeouts::watchdog_interval`, Linux's 2 s), and the caller also runs it
  after an LSC. `LinkEvent::ResetRequired` and `Fault::PhyHung` mean "down,
  reset, configure, up".
* QEMU 11's e1000e splits the FCS into its own descriptor when `RCTL.SECRC` is
  clear; with Linux's default `CrcStripping` (the crate's default) that path is
  never taken. The same QEMU does not recompute `PBA.TXA` when `PBA` is
  written; `mac::tx_fifo_limit` reproduces Linux's u32 arithmetic so the limit
  comes out as 24 KiB there, as it does for Linux.
* `Hw::is_gone()` (a `STATUS` of all ones) turns into `Error::Gone` at
  the start of every control-path operation; data-path functions never block.

## Cohesion pass 4

* **Errors** are an `hw::errors!` vocabulary: every `Config(&str)` and
  `Unsupported(&str)` became a typed row (`Fault::ForcedLink`,
  `Fault::PcsLock`, `Fault::RarWrite`, `Invalid::FlowControl`,
  `Unsupported::Es2lan`, ...). The shared `SWSM`/`EECD` protocols report
  a `Timeout` on their wait label like igb/igc; only the e1000e-only
  `MDIO_SW_OWNERSHIP`/`SWFLAG` protocols keep `Fault::SemaphoreBusy`.
* **Waits** go through `hw::wait::{until, bit}` with a `Wait` label and a
  `Bound` (`Timeouts` lost its 23 `*_poll` twins); every retry count is in
  `Config.retries: Retries` (6 literal loops gone) and the three literal
  sleeps are `Timeouts` fields. `wait_autoneg`, whose look is an awaited PHY read,
  keeps its loop over `hw::wait::Paced` (label `Wait::Autoneg`), so it
  reports `Event::Waited` like every other wait.
* **Quirks** hold configuration only. Linux's run-time flag bits
  (`FLAG_RESTART_NOW`, `FLAG2_DISABLE_AIM`, `FLAG_MSI_ENABLED`, ...) are
  gone from `Quirks`; what the driver observes lives in `ctrl::Detected`.
  The `get_variants` refinement runs at attach and once more when the PHY
  is identified (the ICH8 IFE and LSC-gig-drop bits depend on the PHY
  type): identify-time resolution, never a later `|=`.
* **Chip rows** (`chip.rs`) replace the `match` ladders on `MacType` and
  `Family`: the sequence family, PHY scheme, semaphore protocols, NVM path,
  RAR/MTA sizes, cfg-done style, SMBI policy, flow-control profile, LPLU and
  manageability variants, the 82571 errata bits, the ICR bit 22 meaning,
  the PCH PHY workaround set (`PchPhy::{Hv, Lv}`: Linux's `_hv_`/`_lv_`
  functions after a PHY reset, on link change and for the OEM bits) and
  the LCD configuration are columns. Phase 4 turned the remaining one-chip
  facts into columns too (`gates_phy_config`, `mdic_gap`, `kmrn_lock_loss`,
  `gig_downshift`, `fifo_corruption`, `clear_status_bit31`,
  `no_snoop_inverted`, `bank_in_eecd`, `crc_offset_noise`, `tx_pause_hang`,
  `phy_cfg_counter_50ms`, `emi_rx_config`, `pll_gate_1000`,
  `k1_off_workaround`, `tx_corruption_errata`, `accept_uninit_checksum`,
  `msix_ack_dis`, and the ICH `TARC(0)` bits in `tarc0_init`): about 35
  `== MacType::X` tests are gone. No `match` on the MAC type remains
  outside the table builder; 42 comparisons remain. 40 are Linux's
  generation gates inside PCH workarounds (`mac >= e1000_pch_lpt`), a
  property of the silicon generation that reads the same as Linux; the
  other two are a step of Linux's fall-through `switch` in
  `e1000_init_phy_workarounds_pchlan()` and the 82573 guard in
  `e1000_check_alt_mac_addr_generic()` (dead behind `laa_copy`, kept for
  cross-reference).
* **MDIC** is `intel_eth::mdic::Mdic` with e1000e's three additions
  (`check_offset`, `retry` with Linux's `mdelay(10)`, the 82579 `gap`);
  e1000e's own transaction loop is gone. A gone device is not retried.
* **Register-only helpers** (`set_mac_addr`, `get_hw_control`,
  `release_hw_control`, `configure_tx`, `set_rx_mode`, `set_vlan_filter`,
  `flush_descriptors`, `update_adaptive`, and `Mac::{rar_set,
  init_rx_addrs, update_mc_addr_list, clear_mta, clear_vfta, write_vfta,
  config_collision_dist, update_adaptive}`) take the register block; the
  private no-op `Hal` they built a `Hw` from is gone.
* **Audit findings (Phase 4)**, each fixed with the audit as its regression
  test:
  * *Ring zeroing not fenced.* `configure_tx`/`configure_rx` programmed
    `TDBAL..TDT`/`RDBAL..RDT` and only then zeroed the ring
    (`TxQueue::reset`/`RxQueue::reset`), and `configure` wrote `MTA` after
    `TxQueue::new`/`RxQueue::new` zeroed the rings, with no
    `Fence::DmaWrite` in either place. Linux zeroes the ring at
    allocation or in `e1000_clean_*_ring()`, and the `wmb()` in the
    `writel()` of `TDBAL`/`RDBAL` orders it. Now the queues are zeroed
    first, then fenced, then programmed, and `configure` fences once
    before its first register write. `configure_tx` takes a
    `hal: &impl Barrier`.
  * *Ok from a removed device.* With the device gone part-way through,
    `Controller::new`, `reset`, `read_mac_addr` and `configure` returned
    `Ok` built from all-ones reads (in about 1,000 of the 1,400 removal
    points), and the watchdog reported `LinkEvent::Up` from an all-ones
    `STATUS` (27 points). Linux e1000e has no check; igb and igc have one
    (`igb_rd32()`/`igc_rd32()`, "PCIe link lost"). Each of these
    operations now ends with one `STATUS` read and returns `Error::Gone` if
    it reads all ones, and a watchdog that sees `Gone` marks the
    controller `Failed`.
* **Carving** (D8.4): `i82571.rs`/`ich8lan.rs` became `lan.rs` and
  `pch/{flash,phy,power,link,filters}.rs`, with descriptive names
  (`wait_cfg_done`, `identify_phy_pch`, `check_serdes_link`,
  `set_d0_lplu_poemb`, `check_phy_hang`, ...). `lan.rs` stays one file: at
  640 lines it is one concern (the 82571-family sequences).
* **Future sizes** (`size_of_val`, x86_64, `NopHal` + `hw::testing::ZeroMmio`):
  `reset` 1720 bytes, `watchdog` 1624 bytes, `update_stats` 1856 bytes
  (it holds the `HwStats` total it commits only after the `Gone` check
  across the PHY-page await), `configure` 1264 bytes. Most
  of it is the `Config` copy the `Hw` environment borrows from (1.3 KiB,
  dominated by `Timeouts`).

## Known gaps

* 80003ES2LAN (`80003es2lan.c`): `Controller::new` returns
  `Unsupported::Es2lan`. The GG82563 PHY and Kumeran link setup are not ported.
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
  reading `PCICFG_DESC_RING_STATUS` through the caller's `hw::PciConfig`;
  Linux calls it from `e1000e_reset` on SPT+ only, so the caller decides when.
* The LTR capability values for `platform_pm_pch_lpt` come from PCI config space;
  the caller provides them through `IchState::ltr_max`.
* Statistics: the PHY-page path (`e1000e_update_phy_stats()`, PCH) is tested
  through its pure parts only (`stats::add_phy`, the plan tables, Kani over
  the plan rows); the model is an 82574L and has no HV PHY statistics page.
  On a failed `HV_COLC_LOWER` read Linux re-adds the previous collision
  delta; this driver adds nothing.
